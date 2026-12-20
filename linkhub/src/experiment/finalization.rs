//! Durable, experiment-scoped artifact outcomes, independent of the active run.

use std::{collections::BTreeMap, path::PathBuf, sync::Arc};

use serde::{Deserialize, Serialize};
use tokio::{
    fs,
    sync::{Mutex, watch},
};
use uuid::Uuid;

const STATUS_FILE: &str = "finalization.json";

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ArtifactState {
    Pending,
    Running,
    Complete,
    Skipped,
    Failed,
    Cancelled,
}

impl ArtifactState {
    fn terminal(&self) -> bool {
        matches!(
            self,
            Self::Complete | Self::Skipped | Self::Failed | Self::Cancelled
        )
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct ArtifactTask {
    pub id: String,
    pub label: String,
    pub state: ArtifactState,
    pub phase: String,
    pub received_bytes: u64,
    pub total_bytes: Option<u64>,
    pub error: Option<String>,
    pub retryable: bool,
    pub cancellable: bool,
    pub blocks_new_run: bool,
}

impl ArtifactTask {
    pub fn pending(id: &str, label: &str) -> Self {
        Self {
            id: id.into(),
            label: label.into(),
            state: ArtifactState::Pending,
            phase: "Waiting".into(),
            received_bytes: 0,
            total_bytes: None,
            error: None,
            retryable: false,
            cancellable: false,
            blocks_new_run: false,
        }
    }
}

#[async_trait::async_trait]
pub trait ArtifactWork: Send + Sync + 'static {
    fn task(&self) -> ArtifactTask;
    fn retryable(&self) -> bool {
        true
    }
    fn retain_resources_on_failure(&self) -> bool {
        false
    }
    async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String>;
    async fn cancel(&self) -> Result<(), String> {
        Ok(())
    }
}

pub struct TaskContext {
    pub store: Arc<FinalizationStore>,
    pub experiment_id: Uuid,
    pub task_id: String,
}

impl TaskContext {
    pub async fn current(&self) -> Result<ArtifactTask, String> {
        self.store
            .get(self.experiment_id)
            .await?
            .tasks
            .into_iter()
            .find(|task| task.id == self.task_id)
            .ok_or("Artifact disappeared".into())
    }

    pub async fn progress(
        &self,
        phase: &str,
        bytes: u64,
        total: Option<u64>,
        cancellable: bool,
    ) -> Result<(), String> {
        let mut task = self.current().await?;
        task.state = ArtifactState::Running;
        task.phase = phase.into();
        task.received_bytes = bytes;
        task.total_bytes = total;
        task.cancellable = cancellable;
        self.store.set_task(self.experiment_id, task).await
    }

    pub async fn release_resources(&self) -> Result<(), String> {
        let mut task = self.current().await?;
        task.blocks_new_run = false;
        self.store.set_task(self.experiment_id, task).await
    }
}

impl ArtifactTask {
    pub fn finish(mut self, state: ArtifactState, phase: &str) -> Self {
        self.state = state;
        self.phase = phase.into();
        self
    }

    pub fn fail(mut self, error: String, retryable: bool) -> Self {
        self.state = ArtifactState::Failed;
        self.error = Some(error);
        self.retryable = retryable;
        self
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct ExperimentFinalization {
    pub experiment_id: Uuid,
    pub name: String,
    pub directory: PathBuf,
    pub tasks: Vec<ArtifactTask>,
    pub complete: bool,
    pub acknowledged: bool,
    pub cancel_requested: bool,
}

impl ExperimentFinalization {
    fn refresh(&mut self) {
        self.complete = self.tasks.iter().all(|task| task.state.terminal());
    }
}

pub struct FinalizationStore {
    root: PathBuf,
    jobs: Mutex<Option<BTreeMap<Uuid, ExperimentFinalization>>>,
    running: Mutex<BTreeMap<(Uuid, String), watch::Sender<bool>>>,
}

impl FinalizationStore {
    pub fn new(root: PathBuf) -> Self {
        Self {
            root,
            jobs: Mutex::new(None),
            running: Mutex::new(BTreeMap::new()),
        }
    }

    async fn load(
        &self,
        jobs: &mut Option<BTreeMap<Uuid, ExperimentFinalization>>,
    ) -> Result<(), String> {
        if jobs.is_some() {
            return Ok(());
        }
        let mut loaded = BTreeMap::new();
        let mut entries = match fs::read_dir(&self.root).await {
            Ok(entries) => entries,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                *jobs = Some(loaded);
                return Ok(());
            }
            Err(error) => return Err(format!("Read experiment directories: {error}")),
        };
        while let Some(entry) = entries
            .next_entry()
            .await
            .map_err(|error| error.to_string())?
        {
            if !entry
                .file_type()
                .await
                .map_err(|error| error.to_string())?
                .is_dir()
            {
                continue;
            }
            let path = entry.path().join(STATUS_FILE);
            let bytes = match fs::read(&path).await {
                Ok(bytes) => bytes,
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => continue,
                Err(error) => return Err(format!("Read {}: {error}", path.display())),
            };
            let mut job: ExperimentFinalization = serde_json::from_slice(&bytes)
                .map_err(|error| format!("Read {}: {error}", path.display()))?;
            // Only the directory containing the sidecar may receive artifact writes.
            job.directory = entry.path();
            let mut interrupted = false;
            for task in &mut job.tasks {
                // A dependent skipped after a failed journal save may still own a camera.
                if !task.state.terminal()
                    || (task.state == ArtifactState::Skipped && task.blocks_new_run)
                {
                    task.state = ArtifactState::Failed;
                    task.error = Some("LinkHub restarted before this artifact finished; existing files were preserved".into());
                    task.phase = "Interrupted".into();
                    task.cancellable = false;
                    task.blocks_new_run &= task.retryable;
                    interrupted = true;
                }
            }
            job.refresh();
            if interrupted {
                persist(&job).await?;
            }
            loaded.insert(job.experiment_id, job);
        }
        *jobs = Some(loaded);
        Ok(())
    }

    pub async fn list(&self) -> Result<Vec<ExperimentFinalization>, String> {
        let mut jobs = self.jobs.lock().await;
        self.load(&mut jobs).await?;
        Ok(jobs.as_ref().expect("loaded").values().cloned().collect())
    }

    pub async fn get(&self, id: Uuid) -> Result<ExperimentFinalization, String> {
        self.list()
            .await?
            .into_iter()
            .find(|job| job.experiment_id == id)
            .ok_or_else(|| format!("No finalization for experiment {id}"))
    }

    pub async fn latest(
        &self,
        exclude: Option<Uuid>,
    ) -> Result<Option<ExperimentFinalization>, String> {
        Ok(self
            .list()
            .await?
            .into_iter()
            .filter(|job| !job.acknowledged && Some(job.experiment_id) != exclude)
            .max_by(|a, b| a.directory.cmp(&b.directory)))
    }

    pub async fn insert(&self, mut job: ExperimentFinalization) -> Result<(), String> {
        let mut jobs = self.jobs.lock().await;
        self.load(&mut jobs).await?;
        job.refresh();
        persist(&job).await?;
        jobs.as_mut()
            .expect("loaded")
            .insert(job.experiment_id, job);
        Ok(())
    }

    pub async fn set_task(&self, id: Uuid, task: ArtifactTask) -> Result<(), String> {
        self.modify(id, |job| {
            let target = job
                .tasks
                .iter_mut()
                .find(|target| target.id == task.id)
                .ok_or_else(|| format!("Unknown artifact {}", task.id))?;
            *target = task;
            Ok(())
        })
        .await
        .map(|_| ())
    }

    pub async fn acknowledge(&self, id: Uuid) -> Result<ExperimentFinalization, String> {
        self.modify(id, |job| {
            if job.tasks.iter().any(|task| task.blocks_new_run) {
                return Err("Finish camera cleanup before dismissing this finalization".into());
            }
            if !job.complete {
                return Err("Artifacts are still finishing".into());
            }
            job.acknowledged = true;
            Ok(())
        })
        .await
    }

    pub async fn begin_retry(&self, id: Uuid) -> Result<ExperimentFinalization, String> {
        self.modify(id, |job| {
            if !job.complete {
                return Err("Artifacts are already running".into());
            }
            let mut retrying = false;
            for task in &mut job.tasks {
                if matches!(task.state, ArtifactState::Failed | ArtifactState::Cancelled)
                    && task.retryable
                {
                    task.state = ArtifactState::Pending;
                    task.error = None;
                    task.phase = "Retry queued".into();
                    retrying = true;
                }
            }
            if !retrying {
                return Err("No retryable artifacts".into());
            }
            job.acknowledged = false;
            job.cancel_requested = false;
            Ok(())
        })
        .await
    }

    pub async fn cancel(&self, id: Uuid) -> Result<ExperimentFinalization, String> {
        let job = self
            .modify(id, |job| {
                if job.complete {
                    return Err("Finalization is already finished".into());
                }
                job.cancel_requested = true;
                Ok(())
            })
            .await?;
        for ((experiment_id, _), sender) in self.running.lock().await.iter() {
            if *experiment_id == id {
                // A task may have completed between persisting the request and signalling it.
                let _ = sender.send(true);
            }
        }
        Ok(job)
    }

    pub async fn execute(
        self: &Arc<Self>,
        id: Uuid,
        work: Arc<dyn ArtifactWork>,
    ) -> Result<ArtifactTask, String> {
        let mut task = work.task();
        task.retryable = work.retryable();
        task.state = ArtifactState::Running;
        let key = (id, task.id.clone());
        let (cancel, mut cancelled) = watch::channel(self.get(id).await?.cancel_requested);
        {
            let mut running = self.running.lock().await;
            if running.contains_key(&key) {
                return Err("Artifact task is already running".into());
            }
            running.insert(key.clone(), cancel);
        }
        if let Err(error) = self.set_task(id, task.clone()).await {
            self.running.lock().await.remove(&key);
            return Err(error);
        }
        let context = TaskContext {
            store: self.clone(),
            experiment_id: id,
            task_id: task.id.clone(),
        };
        let result = {
            let running = work.run(&context);
            tokio::pin!(running);
            let cancellation = async {
                if !*cancelled.borrow_and_update() {
                    let _ = cancelled.changed().await;
                }
                loop {
                    if context.current().await.is_ok_and(|task| task.cancellable) {
                        break;
                    }
                    tokio::time::sleep(std::time::Duration::from_millis(50)).await;
                }
            };
            tokio::select! {
                result = &mut running => Some(result),
                _ = cancellation => None,
            }
        };
        let mut task = match result {
            Some(Ok(task)) => task,
            Some(Err(error)) => {
                let mut task = context.current().await?.fail(error, work.retryable());
                task.blocks_new_run &= work.retain_resources_on_failure();
                task
            }
            None => {
                let mut task = context.current().await?;
                match work.cancel().await {
                    Ok(()) => {
                        task.state = ArtifactState::Cancelled;
                        task.phase = "Cancelled; existing files preserved".into();
                        task.retryable = work.retryable();
                    }
                    Err(error) => {
                        task = task.fail(
                            format!("Cancellation cleanup failed: {error}"),
                            work.retryable(),
                        );
                    }
                }
                task
            }
        };
        task.cancellable = false;
        if matches!(
            task.state,
            ArtifactState::Complete | ArtifactState::Skipped | ArtifactState::Cancelled
        ) {
            task.blocks_new_run = false;
        }
        let result = self.set_task(id, task.clone()).await;
        self.running.lock().await.remove(&key);
        result?;
        Ok(task)
    }

    pub fn spawn(self: &Arc<Self>, id: Uuid, work: Arc<dyn ArtifactWork>) {
        let store = self.clone();
        tokio::spawn(async move {
            if let Err(error) = store.execute(id, work).await {
                tracing::error!(%error, %id, "artifact task status failed");
            }
        });
    }

    async fn modify(
        &self,
        id: Uuid,
        change: impl FnOnce(&mut ExperimentFinalization) -> Result<(), String>,
    ) -> Result<ExperimentFinalization, String> {
        let mut jobs = self.jobs.lock().await;
        self.load(&mut jobs).await?;
        let jobs = jobs.as_mut().expect("loaded");
        let mut job = jobs
            .get(&id)
            .cloned()
            .ok_or_else(|| format!("No finalization for experiment {id}"))?;
        change(&mut job)?;
        job.refresh();
        persist(&job).await?;
        jobs.insert(id, job.clone());
        Ok(job)
    }
}

async fn persist(job: &ExperimentFinalization) -> Result<(), String> {
    let path = job.directory.join(STATUS_FILE);
    let temporary = path.with_extension("json.partial");
    let bytes = serde_json::to_vec_pretty(job).map_err(|error| error.to_string())?;
    fs::write(&temporary, bytes)
        .await
        .map_err(|error| format!("Write {}: {error}", temporary.display()))?;
    fs::rename(&temporary, &path)
        .await
        .map_err(|error| format!("Publish {}: {error}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FailingTask {
        release: bool,
    }

    #[async_trait::async_trait]
    impl ArtifactWork for FailingTask {
        fn task(&self) -> ArtifactTask {
            let mut task = ArtifactTask::pending("resource", "Resource owner");
            task.blocks_new_run = true;
            task
        }
        fn retain_resources_on_failure(&self) -> bool {
            true
        }
        async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String> {
            if self.release {
                context.release_resources().await?;
            }
            Err("Transfer failed".into())
        }
    }

    #[tokio::test]
    async fn failures_only_keep_resources_that_have_not_been_released() {
        let root = tempfile::tempdir().unwrap();
        let store = Arc::new(FinalizationStore::new(root.path().into()));
        for release in [false, true] {
            let id = Uuid::new_v4();
            let directory = root.path().join(id.to_string());
            fs::create_dir(&directory).await.unwrap();
            let worker = Arc::new(FailingTask { release });
            store
                .insert(ExperimentFinalization {
                    experiment_id: id,
                    name: "Resources".into(),
                    directory,
                    tasks: vec![worker.task()],
                    complete: false,
                    acknowledged: false,
                    cancel_requested: false,
                })
                .await
                .unwrap();
            let task = store.execute(id, worker).await.unwrap();
            assert_eq!(task.state, ArtifactState::Failed);
            assert_eq!(task.blocks_new_run, !release);
            assert_eq!(store.acknowledge(id).await.is_ok(), release);
        }
    }

    struct WaitingTask {
        id: &'static str,
        started: tokio::sync::Notify,
        release: tokio::sync::Notify,
    }

    #[async_trait::async_trait]
    impl ArtifactWork for WaitingTask {
        fn task(&self) -> ArtifactTask {
            ArtifactTask::pending(self.id, self.id)
        }

        async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String> {
            context
                .progress("Required cleanup", 50, Some(100), false)
                .await?;
            self.started.notify_one();
            self.release.notified().await;
            context.progress("Transfer", 50, Some(100), true).await?;
            std::future::pending().await
        }
    }

    #[tokio::test]
    async fn whole_job_cancel_preserves_completed_work_and_waits_for_required_cleanup() {
        let root = tempfile::tempdir().unwrap();
        let directory = root.path().join("run");
        fs::create_dir(&directory).await.unwrap();
        let id = Uuid::new_v4();
        let store = Arc::new(FinalizationStore::new(root.path().into()));
        store
            .insert(ExperimentFinalization {
                experiment_id: id,
                name: "cancel".into(),
                directory,
                tasks: vec![
                    ArtifactTask::pending("journal", "Journal")
                        .finish(ArtifactState::Complete, "Saved"),
                    ArtifactTask::pending("one", "First worker"),
                    ArtifactTask::pending("two", "Second worker"),
                ],
                complete: false,
                acknowledged: false,
                cancel_requested: false,
            })
            .await
            .unwrap();
        let first = Arc::new(WaitingTask {
            id: "one",
            started: tokio::sync::Notify::new(),
            release: tokio::sync::Notify::new(),
        });
        let second = Arc::new(WaitingTask {
            id: "two",
            started: tokio::sync::Notify::new(),
            release: tokio::sync::Notify::new(),
        });
        store.spawn(id, first.clone());
        store.spawn(id, second.clone());
        first.started.notified().await;
        second.started.notified().await;
        let job = store.cancel(id).await.unwrap();
        assert!(job.cancel_requested);
        assert!(!job.complete);
        assert!(
            job.tasks
                .iter()
                .skip(1)
                .all(|task| task.state == ArtifactState::Running)
        );
        first.release.notify_one();
        second.release.notify_one();
        let finished = tokio::time::timeout(std::time::Duration::from_secs(3), async {
            loop {
                let job = store.get(id).await.unwrap();
                if job.complete {
                    break job;
                }
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            }
        })
        .await
        .unwrap();
        assert_eq!(finished.tasks[0].state, ArtifactState::Complete);
        for task in finished.tasks.iter().skip(1) {
            assert_eq!(task.state, ArtifactState::Cancelled);
            assert_eq!(task.received_bytes, 50);
            assert!(task.retryable);
        }
        let retried = store.begin_retry(id).await.unwrap();
        assert!(!retried.cancel_requested);
        assert_eq!(retried.tasks[0].state, ArtifactState::Complete);
        assert!(
            retried
                .tasks
                .iter()
                .skip(1)
                .all(|task| task.state == ArtifactState::Pending)
        );
    }

    #[tokio::test]
    async fn recovery_marks_interrupted_work_and_retries_only_failures() {
        let root = tempfile::tempdir().unwrap();
        let directory = root.path().join("run");
        fs::create_dir(&directory).await.unwrap();
        let id = Uuid::new_v4();
        let store = FinalizationStore::new(root.path().into());
        let mut camera = ArtifactTask::pending("gopro", "GoPro");
        camera.retryable = true;
        camera.blocks_new_run = true;
        let mut phone = ArtifactTask::pending("phone:one", "Phone");
        phone.blocks_new_run = true;
        store
            .insert(ExperimentFinalization {
                experiment_id: id,
                name: "test".into(),
                directory,
                tasks: vec![
                    ArtifactTask::pending("journal", "Journal")
                        .finish(ArtifactState::Complete, "Saved"),
                    camera,
                    phone,
                ],
                complete: false,
                acknowledged: false,
                cancel_requested: false,
            })
            .await
            .unwrap();
        let recovered = FinalizationStore::new(root.path().into());
        let job = recovered.get(id).await.unwrap();
        assert!(job.complete);
        assert_eq!(job.tasks[0].state, ArtifactState::Complete);
        assert_eq!(job.tasks[1].state, ArtifactState::Failed);
        assert!(job.tasks[1].retryable);
        assert!(job.tasks[1].blocks_new_run);
        assert!(!job.tasks[2].blocks_new_run);
        assert!(!job.tasks[2].retryable);
        assert!(recovered.acknowledge(id).await.is_err());
        let job = recovered.begin_retry(id).await.unwrap();
        assert!(!job.complete);
        assert_eq!(job.tasks[0].state, ArtifactState::Complete);
        assert_eq!(job.tasks[1].state, ArtifactState::Pending);
        assert!(recovered.begin_retry(id).await.is_err());
        assert!(recovered.acknowledge(id).await.is_err());
    }

    #[tokio::test]
    async fn recovery_after_failed_journal_releases_phones_and_retries_owned_camera() {
        let root = tempfile::tempdir().unwrap();
        let directory = root.path().join("run");
        fs::create_dir(&directory).await.unwrap();
        let id = Uuid::new_v4();
        let store = FinalizationStore::new(root.path().into());
        let skipped = |id: &str, retryable| {
            let mut task = ArtifactTask::pending(id, id).finish(
                ArtifactState::Skipped,
                "Not started: retry the journal save first",
            );
            task.retryable = retryable;
            task.blocks_new_run = true;
            task
        };
        store
            .insert(ExperimentFinalization {
                experiment_id: id,
                name: "test".into(),
                directory,
                tasks: vec![
                    ArtifactTask::pending("journal", "Journal").fail("Disk full".into(), true),
                    skipped("gopro", true),
                    skipped("phone:one", false),
                ],
                complete: false,
                acknowledged: false,
                cancel_requested: false,
            })
            .await
            .unwrap();
        let recovered = FinalizationStore::new(root.path().into());
        let job = recovered.get(id).await.unwrap();
        assert_eq!(job.tasks[1].state, ArtifactState::Failed);
        assert!(job.tasks[1].retryable && job.tasks[1].blocks_new_run);
        assert_eq!(job.tasks[2].state, ArtifactState::Failed);
        assert!(!job.tasks[2].blocks_new_run);
        let job = recovered.begin_retry(id).await.unwrap();
        assert_eq!(job.tasks[1].state, ArtifactState::Pending);
    }
}
