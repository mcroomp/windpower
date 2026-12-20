//! Composes independent artifact workers without owning experiment or safety state.
use super::{
    ActiveExperiment, ExperimentError, ExperimentVehicle, VIDEO_GRACE,
    camera::PhoneCameras,
    finalization::{
        ArtifactState, ArtifactTask, ArtifactWork, ExperimentFinalization, FinalizationStore,
    },
    gopro_camera::GoProRecorder,
    onboard_logs_task::{self, OnboardLogsTask},
    phone_task::PhoneTask,
};
use crate::journal::JournalHandle;
use std::{
    path::PathBuf,
    sync::{Arc, atomic::AtomicU64},
    time::Instant,
};
use uuid::Uuid;

pub struct ExperimentArtifacts {
    pub status: Arc<FinalizationStore>,
    source: Option<Arc<dyn ExperimentVehicle>>,
    journal: JournalHandle,
    sequence: Arc<AtomicU64>,
    cameras: Arc<PhoneCameras>,
    pub(super) recorder: Arc<GoProRecorder>,
}

impl ExperimentArtifacts {
    pub(super) fn new(
        directory: PathBuf,
        journal: JournalHandle,
        source: Option<Arc<dyn ExperimentVehicle>>,
        sequence: Arc<AtomicU64>,
        cameras: Arc<PhoneCameras>,
        recorder: Arc<GoProRecorder>,
    ) -> Self {
        Self {
            status: Arc::new(FinalizationStore::new(directory)),
            source,
            journal,
            sequence,
            cameras,
            recorder,
        }
    }

    pub(super) async fn ensure_resources_free(&self) -> Result<(), ExperimentError> {
        let finishing = self
            .status
            .list()
            .await
            .map_err(ExperimentError::Artifact)?;
        if finishing
            .iter()
            .any(|job| job.tasks.iter().any(|task| task.blocks_new_run))
        {
            return Err(ExperimentError::Artifact(
                "The previous experiment still owns camera resources; finish or retry its artifacts first".into(),
            ));
        }
        Ok(())
    }

    fn workers(&self, experiment: &ActiveExperiment) -> Vec<Arc<dyn ArtifactWork>> {
        let mut workers: Vec<Arc<dyn ArtifactWork>> = vec![Arc::new(OnboardLogsTask {
            source: self.source.clone(),
            directory: experiment.directory.clone(),
            experiment_id: experiment.id,
            at_start: experiment.onboard_logs_at_start.clone(),
            journal: self.journal.clone(),
            sequence: self.sequence.clone(),
        })];
        for (stream, label) in self.cameras.expected() {
            workers.push(Arc::new(PhoneTask {
                videos: self.cameras.sessions(),
                id: experiment.id,
                stream,
                label,
                deadline: Instant::now() + VIDEO_GRACE,
            }));
        }
        if let Some(worker) = self
            .recorder
            .task(experiment.id, experiment.directory.clone())
        {
            workers.push(worker);
        }
        workers
    }

    pub(super) fn descriptors(&self) -> Vec<ArtifactTask> {
        let mut journal = ArtifactTask::pending("journal", "Journal save");
        journal.retryable = true;
        let mut onboard = ArtifactTask::pending("onboard_logs", "Onboard logs");
        onboard.retryable = true;
        let mut tasks = vec![journal, onboard];
        for (stream, label) in self.cameras.expected() {
            let mut task =
                ArtifactTask::pending(&format!("phone:{stream}"), &format!("Phone: {label}"));
            task.blocks_new_run = true;
            tasks.push(task);
        }
        let mut camera = ArtifactTask::pending("gopro", "GoPro original video");
        camera.retryable = self.recorder.enabled();
        camera.blocks_new_run = self.recorder.enabled();
        if !self.recorder.enabled() {
            camera = camera.finish(ArtifactState::Skipped, "Camera disabled");
        }
        tasks.push(camera);
        tasks
    }

    /// Persists a fresh pending finalization from the current task
    /// descriptors. Called once at start (before camera startup, so a crash
    /// still exposes recovery) and again at stop after `freeze()` locks in
    /// the final expected-phone set.
    pub(super) async fn track(&self, experiment: &ActiveExperiment) -> Result<(), ExperimentError> {
        self.status
            .insert(ExperimentFinalization {
                experiment_id: experiment.id,
                name: experiment.name.clone(),
                directory: experiment.directory.clone(),
                tasks: self.descriptors(),
                complete: false,
                acknowledged: false,
                cancel_requested: false,
            })
            .await
            .map_err(ExperimentError::Artifact)
    }

    pub(super) fn freeze(&self) {
        self.cameras.freeze();
    }

    pub(super) fn dispatch(&self, experiment: &ActiveExperiment) {
        for worker in self.workers(experiment) {
            self.status.spawn(experiment.id, worker);
        }
    }

    pub(super) async fn retry(&self, id: Uuid) -> Result<ExperimentFinalization, ExperimentError> {
        let job = self
            .status
            .begin_retry(id)
            .await
            .map_err(ExperimentError::Artifact)?;
        for task in &job.tasks {
            if task.state != ArtifactState::Pending {
                continue;
            }
            match task.id.as_str() {
                "gopro" => {
                    if let Some(worker) = self.recorder.task(id, job.directory.clone()) {
                        self.status.spawn(id, worker);
                    } else {
                        self.status
                            .set_task(
                                id,
                                task.clone().fail(
                                    "Enable the configured camera before retrying".into(),
                                    true,
                                ),
                            )
                            .await
                            .map_err(ExperimentError::Artifact)?;
                    }
                }
                "onboard_logs" => {
                    let at_start = match onboard_logs_task::read_summary(&job.directory).await {
                        Ok(summary) => serde_json::from_value(summary["at_start"].clone())
                            .map_err(|error| format!("Missing onboard log baseline: {error}")),
                        Err(error) => Err(format!("Read onboard log baseline: {error}")),
                    };
                    self.status.spawn(
                        id,
                        Arc::new(OnboardLogsTask {
                            source: self.source.clone(),
                            directory: job.directory.clone(),
                            experiment_id: id,
                            at_start,
                            journal: self.journal.clone(),
                            sequence: self.sequence.clone(),
                        }),
                    );
                }
                _ => {
                    self.status.set_task(id, task.clone().fail(
                        "This task cannot resume after a service restart; existing files and the original journal are preserved".into(), false,
                    )).await.map_err(ExperimentError::Artifact)?;
                }
            }
        }
        self.status.get(id).await.map_err(ExperimentError::Artifact)
    }
}
