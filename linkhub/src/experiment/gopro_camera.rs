//! GoPro job ownership; protocol-specific requests remain in the host adapter.
use super::{
    ActiveExperiment,
    finalization::ArtifactWork,
    gopro::{GoProConfig, GoProStatus},
    gopro_task::GoProTask,
};
use std::{
    path::PathBuf,
    sync::{Arc, Mutex},
};
use uuid::Uuid;

pub struct GoProRecorder {
    config: Option<GoProConfig>,
    status: Arc<Mutex<GoProStatus>>,
    operation: Arc<tokio::sync::Mutex<()>>,
}

impl GoProRecorder {
    pub(super) fn new(config: Option<GoProConfig>) -> Self {
        Self {
            status: Arc::new(Mutex::new(GoProStatus::new(config.as_ref()))),
            config,
            operation: Arc::new(tokio::sync::Mutex::new(())),
        }
    }

    pub(super) fn enabled(&self) -> bool {
        self.config.is_some()
    }

    pub(super) fn task(&self, id: Uuid, directory: PathBuf) -> Option<Arc<dyn ArtifactWork>> {
        self.config.clone().map(|config| {
            Arc::new(GoProTask {
                config,
                operation: self.operation.clone(),
                status: self.status.clone(),
                id,
                directory,
            }) as Arc<dyn ArtifactWork>
        })
    }

    pub(super) async fn start(&self, experiment: &ActiveExperiment) {
        let Some(config) = self.config.clone() else {
            return;
        };
        let status = self.status.clone();
        let operation = self.operation.clone().lock_owned().await;
        let directory = experiment.directory.clone();
        let id = experiment.id;
        {
            let mut state = status
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            state.state = "starting".into();
            state.error = None;
        }
        tokio::spawn(async move {
            let _operation = operation;
            let result = config.run("start", &directory, id, None).await;
            let mut state = status
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            match result {
                Ok(_) => {
                    state.state = "recording".into();
                    state.error = None;
                }
                Err(error) => {
                    state.state = "failed".into();
                    state.error = Some(error);
                }
            }
        });
    }
    fn status(&self) -> GoProStatus {
        self.status
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone()
    }

    pub async fn check_status(&self, active: Option<ActiveExperiment>) -> GoProStatus {
        let Some(config) = &self.config else {
            return self.status();
        };
        let Some(active) = active.filter(|active| !active.stopping) else {
            return self.status();
        };
        if self.status().state != "recording" {
            return self.status();
        }
        let Ok(_operation) = self.operation.try_lock() else {
            return self.status();
        };
        let result = config
            .run("status", &active.directory, active.id, None)
            .await;
        if !result
            .as_ref()
            .is_ok_and(|value| value["recording"] == true)
        {
            let mut status = self
                .status
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            status.state = "failed".into();
            status.error = Some(match result {
                Err(error) => error,
                Ok(_) => "GoPro is no longer recording".into(),
            });
        }
        self.status()
    }
}
