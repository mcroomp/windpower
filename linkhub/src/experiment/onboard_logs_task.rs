use super::{
    ExperimentVehicle,
    finalization::{ArtifactState, ArtifactTask, ArtifactWork, TaskContext},
    marker, write_file,
};
use crate::{journal::JournalHandle, records::DiagnosticLevel};
use serde_json::{Map, Value, json};
use std::{
    path::{Path, PathBuf},
    sync::{Arc, atomic::AtomicU64},
};
use tokio::fs;
use uuid::Uuid;
pub(super) const ONBOARD_LOGS_FILE: &str = "onboard_logs.json";

pub(super) async fn read_summary(directory: &Path) -> Result<Value, String> {
    let bytes = fs::read(directory.join(ONBOARD_LOGS_FILE))
        .await
        .map_err(|error| error.to_string())?;
    serde_json::from_slice(&bytes).map_err(|error| error.to_string())
}

pub struct OnboardLogProgress<'a> {
    journal: &'a JournalHandle,
    sequence: &'a AtomicU64,
    experiment_id: Uuid,
    id: u16,
    reported_step: u64,
    context: &'a TaskContext,
}

impl OnboardLogProgress<'_> {
    pub(super) async fn update(&mut self, received: u64, total: u64) {
        if total == 0 {
            return;
        }
        let received = received.min(total);
        let percent = (received * 100 / total).min(99);
        let step = percent / 10;
        if step > self.reported_step {
            self.reported_step = step;
            if let Err(error) = self
                .context
                .progress(
                    &format!("Downloading onboard-{}.BIN", self.id),
                    received,
                    Some(total),
                    true,
                )
                .await
            {
                tracing::error!(%error, "could not persist onboard log progress");
            }
            journal_onboard_logs(
                self.journal,
                self.sequence,
                self.experiment_id,
                json!({
                    "state": "progress",
                    "id": self.id,
                    "received_bytes": received,
                    "total_bytes": total,
                    "percent": percent,
                }),
            )
            .await;
        }
    }
}

pub(super) struct OnboardLogsTask {
    pub(super) source: Option<Arc<dyn ExperimentVehicle>>,
    pub(super) directory: PathBuf,
    pub(super) experiment_id: Uuid,
    pub(super) at_start: Result<Vec<(u16, u32)>, String>,
    pub(super) journal: JournalHandle,
    pub(super) sequence: Arc<AtomicU64>,
}

#[async_trait::async_trait]
impl ArtifactWork for OnboardLogsTask {
    fn task(&self) -> ArtifactTask {
        let mut task = ArtifactTask::pending("onboard_logs", "Onboard logs");
        task.cancellable = true;
        task
    }

    async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String> {
        collect_onboard_logs(
            self.source.clone(),
            self.directory.clone(),
            self.experiment_id,
            self.at_start.clone(),
            self.journal.clone(),
            self.sequence.clone(),
            context,
        )
        .await
    }
}

/// Saves every onboard log that is new or has grown since the experiment
/// started as `onboard-<id>.BIN`, summarised in `onboard_logs.json`. Runs after
/// stop, so its outcome is journaled outside the experiment's `mavlog.json`.
async fn collect_onboard_logs(
    source: Option<Arc<dyn ExperimentVehicle>>,
    directory: PathBuf,
    experiment_id: Uuid,
    at_start: Result<Vec<(u16, u32)>, String>,
    journal: JournalHandle,
    sequence: Arc<AtomicU64>,
    context: &TaskContext,
) -> Result<ArtifactTask, String> {
    let summary_path = directory.join(ONBOARD_LOGS_FILE);
    let previous: Option<Value> = match fs::read(&summary_path).await {
        Ok(bytes) => Some(
            serde_json::from_slice(&bytes)
                .map_err(|error| format!("Read onboard log summary: {error}"))?,
        ),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => None,
        Err(error) => return Err(format!("Read onboard log summary: {error}")),
    };
    let write_summary = |summary: Value| {
        let path = summary_path.clone();
        async move {
            let bytes = serde_json::to_vec_pretty(&summary).expect("summary is serializable");
            let temporary = path.with_extension("json.partial");
            write_file(&temporary, &bytes).await?;
            fs::rename(&temporary, &path)
                .await
                .map_err(|error| format!("Publish onboard log summary: {error}"))
        }
    };
    let summary = match (source, at_start) {
        (None, _) => json!({"state": "skipped", "error": "no MAVLink link is configured"}),
        (Some(_), Err(error)) => json!({
            "state": "failed",
            "error": format!("onboard logs were not listed at the start: {error}"),
        }),
        (Some(source), Ok(at_start)) => {
            context
                .progress("Checking onboard logs", 0, None, true)
                .await?;
            let listed = match previous.as_ref().and_then(|summary| summary.get("sources")) {
                Some(sources) => serde_json::from_value::<Vec<(u16, u32)>>(sources.clone())
                    .map_err(|error| format!("Read saved onboard log source set: {error}")),
                None => source.list_onboard_logs().await.map(|now| {
                    now.into_iter()
                        .filter(|entry| !at_start.contains(entry))
                        .collect()
                }),
            };
            match listed {
                Err(error) => json!({"state": "failed", "error": error, "at_start": at_start}),
                Ok(changed) => {
                    let mut logs = previous
                        .as_ref()
                        .and_then(|summary| summary["logs"].as_array())
                        .cloned()
                        .unwrap_or_default();
                    let mut failed = false;
                    write_summary(json!({"state": "downloading", "at_start": at_start, "sources": changed, "logs": logs})).await?;
                    if !changed.is_empty() {
                        journal_onboard_logs(
                            &journal,
                            &sequence,
                            experiment_id,
                            json!({"state": "downloading", "count": changed.len()}),
                        )
                        .await;
                    }
                    for &(id, size) in &changed {
                        let file = format!("onboard-{id}.BIN");
                        if let Some(saved) = previous
                            .as_ref()
                            .and_then(|summary| summary["logs"].as_array())
                            .and_then(|logs| {
                                logs.iter().find(|saved| {
                                    saved["id"] == id
                                        && saved["size"] == size
                                        && saved["bytes"].as_u64().is_some()
                                })
                            })
                        {
                            let metadata = fs::metadata(directory.join(&file))
                                .await
                                .map_err(|error| format!("Check saved onboard log: {error}"))?;
                            if saved["bytes"].as_u64() == Some(metadata.len()) {
                                continue;
                            }
                            return Err(format!(
                                "Saved {file} no longer matches its recorded size"
                            ));
                        }
                        let progress = OnboardLogProgress {
                            journal: &journal,
                            sequence: &sequence,
                            experiment_id,
                            id,
                            reported_step: 0,
                            context,
                        };
                        let saved = match source.download_onboard_log(id, progress).await {
                            Ok(bytes) => {
                                let path = directory.join(&file);
                                let temporary = path.with_extension("BIN.partial");
                                match write_file(&temporary, &bytes).await {
                                    Err(error) => Err(error),
                                    Ok(()) => match fs::hard_link(&temporary, &path).await {
                                        Err(error) => Err(format!(
                                            "Publish {file} without replacing existing data: {error}"
                                        )),
                                        Ok(()) => fs::remove_file(&temporary)
                                            .await
                                            .map(|()| bytes.len())
                                            .map_err(|error| {
                                                format!("Remove temporary onboard log: {error}")
                                            }),
                                    },
                                }
                            }
                            Err(error) => Err(error),
                        };
                        logs.retain(|saved| saved["id"] != id);
                        logs.push(match saved {
                            Ok(bytes) => {
                                json!({"id": id, "size": size, "bytes": bytes, "file": file})
                            }
                            Err(error) => {
                                failed = true;
                                json!({"id": id, "size": size, "error": error})
                            }
                        });
                        write_summary(json!({
                            "state": "downloading", "logs": logs, "at_start": at_start, "sources": changed,
                        })).await?;
                    }
                    json!({
                        "state": if failed { "failed" } else { "complete" },
                        "logs": logs,
                        "at_start": at_start,
                        "sources": changed,
                    })
                }
            }
        }
    };
    write_summary(summary.clone()).await?;
    journal_onboard_logs(&journal, &sequence, experiment_id, summary.clone()).await;
    {
        let mut task = context.current().await?;
        task.phase = "Onboard log collection".into();
        task.state = match summary["state"].as_str() {
            Some("complete") => ArtifactState::Complete,
            Some("skipped") => ArtifactState::Skipped,
            _ => ArtifactState::Failed,
        };
        task.error = summary["error"].as_str().map(str::to_owned);
        if task.state == ArtifactState::Failed && task.error.is_none() {
            task.error =
                Some("One or more onboard logs could not be saved; see onboard_logs.json".into());
        }
        task.retryable = task.state == ArtifactState::Failed && summary["at_start"].is_array();
        Ok(task)
    }
}

async fn journal_onboard_logs(
    journal: &JournalHandle,
    sequence: &AtomicU64,
    experiment_id: Uuid,
    summary: Value,
) {
    let level = if matches!(
        summary["state"].as_str(),
        Some("complete" | "downloading" | "progress")
    ) {
        DiagnosticLevel::Info
    } else {
        DiagnosticLevel::Warning
    };
    let mut fields = Map::new();
    fields.insert("experiment_id".to_owned(), json!(experiment_id));
    fields.insert("onboard_logs".to_owned(), summary.clone());
    let event = marker(
        journal,
        sequence,
        experiment_id,
        level,
        "experiment.onboard_logs",
        format!(
            "Onboard logs {}",
            summary["state"].as_str().unwrap_or("unknown")
        ),
        fields,
    );
    if let Err(error) = journal.append_diagnostic(event).await {
        tracing::warn!(%error, "could not journal onboard log download");
    }
}
