use super::finalization::{ArtifactState, ArtifactTask, ArtifactWork, TaskContext};
use super::gopro::{GoProConfig, GoProStatus};
use std::{
    path::PathBuf,
    sync::{Arc, Mutex},
};
use uuid::Uuid;
pub(super) struct GoProTask {
    pub(super) config: GoProConfig,
    pub(super) operation: Arc<tokio::sync::Mutex<()>>,
    pub(super) status: Arc<Mutex<GoProStatus>>,
    pub(super) id: Uuid,
    pub(super) directory: PathBuf,
}

#[async_trait::async_trait]
impl ArtifactWork for GoProTask {
    fn task(&self) -> ArtifactTask {
        let mut task = ArtifactTask::pending("gopro", "GoPro original video");
        task.blocks_new_run = true;
        task
    }

    fn retain_resources_on_failure(&self) -> bool {
        true
    }

    async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String> {
        let _operation = self.operation.lock().await;
        context
            .progress("Stopping owned camera", 0, None, false)
            .await?;
        match tokio::fs::metadata(self.directory.join("gopro.json")).await {
            Ok(_) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                context.release_resources().await?;
                return Ok(context.current().await?.fail(
                    "Camera preflight did not finish; no owned recording was started".into(),
                    false,
                ));
            }
            Err(error) => return Err(format!("Read camera ownership manifest: {error}")),
        }
        if let Err(error) = self
            .config
            .run("stop", &self.directory, self.id, None)
            .await
        {
            let mut state = self
                .status
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            state.state = "failed".into();
            state.error = Some(error.clone());
            return Err(error);
        }
        {
            let mut state = self
                .status
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            state.state = "idle".into();
            state.error = None;
        }
        if self.config.download_originals {
            // Keep blocking new runs until the download ends so a new start cannot
            // wait on this camera's operation lock while holding the experiment lock.
            context
                .progress("Downloading originals", 0, None, true)
                .await?;
            let fetched = self
                .config
                .run("fetch", &self.directory, self.id, Some(context))
                .await;
            context.release_resources().await?;
            fetched?;
            Ok(context
                .current()
                .await?
                .finish(ArtifactState::Complete, "Original videos saved"))
        } else {
            context.release_resources().await?;
            Ok(context
                .current()
                .await?
                .finish(ArtifactState::Complete, "Original filenames recorded"))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::experiment::finalization::{ExperimentFinalization, FinalizationStore};

    #[tokio::test]
    async fn failed_preflight_without_manifest_releases_camera_without_contacting_it() {
        let root = tempfile::tempdir().unwrap();
        let directory = root.path().join("run");
        tokio::fs::create_dir(&directory).await.unwrap();
        let config = GoProConfig::from_yaml(
            serde_yaml_ng::from_str("enabled: true\nhost: camera.invalid\ntoken: test-token\n")
                .unwrap(),
        )
        .unwrap()
        .unwrap();
        let worker = Arc::new(GoProTask {
            status: Arc::new(Mutex::new(GoProStatus::new(Some(&config)))),
            config,
            operation: Arc::new(tokio::sync::Mutex::new(())),
            id: Uuid::new_v4(),
            directory: directory.clone(),
        });
        let store = Arc::new(FinalizationStore::new(root.path().into()));
        store
            .insert(ExperimentFinalization {
                experiment_id: worker.id,
                name: "Preflight".into(),
                directory,
                tasks: vec![worker.task()],
                complete: false,
                acknowledged: false,
                cancel_requested: false,
            })
            .await
            .unwrap();
        let task = store.execute(worker.id, worker.clone()).await.unwrap();
        assert_eq!(task.state, ArtifactState::Failed);
        assert!(!task.retryable);
        assert!(!task.blocks_new_run);
        assert!(store.acknowledge(worker.id).await.is_ok());
    }
}
