//! Start-of-experiment firmware, parameter, and script capture.
use super::{ActiveExperiment, ExperimentVehicle, marker, write_file};
use crate::{
    journal::JournalHandle,
    protocol::client::{PARAM_PACK_PATH, decode_param_pack},
    records::DiagnosticLevel,
};
use serde::Serialize;
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};
use std::{
    path::{Component, Path, PathBuf},
    sync::{Arc, Mutex, atomic::AtomicU64},
};
use tokio::{fs, io::AsyncWriteExt};
use uuid::Uuid;
pub(super) const SNAPSHOT_FILE: &str = "snapshot.json";
pub(super) const PARAMETERS_FILE: &str = "parameters.json";
pub(super) const PARAM_PACK_FILE: &str = "param.pck";
pub(super) const SCRIPTS_DIRECTORY: &str = "scripts";
const VEHICLE_SCRIPTS: &str = "/APM/scripts";
pub(super) const SNAPSHOT_STREAMS: [&str; 8] = [
    "ATTITUDE_QUATERNION",
    "ATTITUDE_TARGET",
    "SERVO_OUTPUT_RAW",
    "PID_TUNING",
    "RPM",
    "ESC_TELEMETRY_1_TO_4",
    "VIBRATION",
    "BATTERY_STATUS",
];
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SnapshotState {
    Capturing,
    Complete,
    Failed,
}

#[derive(Clone, Debug, Serialize)]
pub struct ScriptFile {
    pub name: String,
    pub bytes: u64,
    pub sha256: String,
}

/// Progress of the start-of-experiment parameter, script and firmware capture.
#[derive(Clone, Debug, Serialize)]
pub struct SnapshotStatus {
    pub state: SnapshotState,
    pub error: Option<String>,
    pub parameter_count: Option<usize>,
    pub scripts: Vec<ScriptFile>,
    pub completed_at_ns: Option<u64>,
}

impl SnapshotStatus {
    pub(super) fn capturing() -> Self {
        Self {
            state: SnapshotState::Capturing,
            error: None,
            parameter_count: None,
            scripts: Vec::new(),
            completed_at_ns: None,
        }
    }
}

pub(super) struct SnapshotCapture {
    source: Option<Arc<dyn ExperimentVehicle>>,
    journal: JournalHandle,
    sequence: Arc<AtomicU64>,
}

impl SnapshotCapture {
    pub(super) fn new(
        source: Option<Arc<dyn ExperimentVehicle>>,
        journal: JournalHandle,
        sequence: Arc<AtomicU64>,
    ) -> Self {
        Self {
            source,
            journal,
            sequence,
        }
    }

    pub(super) fn start(
        &self,
        experiment: &ActiveExperiment,
        active: Arc<Mutex<Option<ActiveExperiment>>>,
    ) {
        tokio::spawn(record_snapshot(
            self.source.clone(),
            experiment.directory.clone(),
            experiment.id,
            active,
            self.journal.clone(),
            self.sequence.clone(),
        ));
    }
}
/// Captures the snapshot, publishes its status on the active experiment (if
/// it is still the same one) and journals the outcome.
pub(super) async fn record_snapshot(
    source: Option<Arc<dyn ExperimentVehicle>>,
    directory: PathBuf,
    experiment_id: Uuid,
    active: Arc<Mutex<Option<ActiveExperiment>>>,
    journal: JournalHandle,
    sequence: Arc<AtomicU64>,
) {
    let status = match &source {
        Some(source) => capture_snapshot(source.as_ref(), &directory, journal.clock()).await,
        None => {
            failed_snapshot(
                &directory,
                "no MAVLink link is configured".to_owned(),
                journal.clock(),
            )
            .await
        }
    };
    let onboard_logs = match &source {
        Some(source) => source.list_onboard_logs().await,
        None => Err("no MAVLink link is configured".to_owned()),
    };
    let (level, message) = match &status.error {
        None => (
            DiagnosticLevel::Info,
            format!(
                "Snapshot captured: {} parameters, {} scripts",
                status.parameter_count.unwrap_or_default(),
                status.scripts.len()
            ),
        ),
        Some(error) => (DiagnosticLevel::Error, format!("Snapshot failed: {error}")),
    };
    let mut fields = Map::new();
    fields.insert("experiment_id".to_owned(), json!(experiment_id));
    fields.insert("snapshot".to_owned(), json!(status));
    let event = marker(
        &journal,
        &sequence,
        experiment_id,
        level,
        "experiment.snapshot",
        message,
        fields,
    );
    if let Err(error) = journal.append_diagnostic(event).await {
        tracing::warn!(%error, "could not journal experiment snapshot outcome");
    }
    // Published after journaling so a completed status implies the record exists.
    if let Some(experiment) = active
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .as_mut()
        .filter(|experiment| experiment.id == experiment_id)
    {
        experiment.snapshot = status;
        experiment.onboard_logs_at_start = onboard_logs;
    }
}

pub(super) fn snapshot_script_path(directory: &Path, name: &str) -> Result<PathBuf, String> {
    let mut components = Path::new(name).components();
    if name.contains(['\\', ':'])
        || name.starts_with('.')
        || !matches!(
            (components.next(), components.next()),
            (Some(Component::Normal(_)), None)
        )
    {
        return Err(format!("refusing unsafe script name {name:?}"));
    }
    Ok(directory.join(name))
}

/// Reads firmware, the packed parameter table and every Lua script, writing
/// them and `snapshot.json` into `directory`.
pub(super) async fn capture_snapshot(
    source: &dyn ExperimentVehicle,
    directory: &Path,
    clock: &crate::clock::UtcClock,
) -> SnapshotStatus {
    let mut status = SnapshotStatus::capturing();
    let result: Result<Map<String, Value>, String> = async {
        let firmware = source.read_firmware().await?;
        let packed = source.read_file(PARAM_PACK_PATH, false).await?;
        let parameters = decode_param_pack(&packed).map_err(|error| error.to_string())?;
        write_file(&directory.join(PARAM_PACK_FILE), &packed).await?;
        let parameter_json = serde_json::to_vec_pretty(&json!({ "parameters": parameters }))
            .expect("parameters are serializable");
        write_file(&directory.join(PARAMETERS_FILE), &parameter_json).await?;
        status.parameter_count = Some(parameters.len());

        let scripts = directory.join(SCRIPTS_DIRECTORY);
        fs::create_dir_all(&scripts)
            .await
            .map_err(|error| format!("create {}: {error}", scripts.display()))?;
        let mut names: Vec<String> = source
            .list_scripts(VEHICLE_SCRIPTS)
            .await?
            .into_iter()
            .filter(|name| name.ends_with(".lua"))
            .collect();
        names.sort();
        for name in names {
            let path = snapshot_script_path(&scripts, &name)?;
            let content = source
                .read_file(&format!("{VEHICLE_SCRIPTS}/{name}"), true)
                .await?;
            let mut file = fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)
                .await
                .map_err(|error| format!("create {}: {error}", path.display()))?;
            file.write_all(&content)
                .await
                .map_err(|error| format!("write {}: {error}", path.display()))?;
            status.scripts.push(ScriptFile {
                bytes: content.len() as u64,
                sha256: format!("{:x}", Sha256::digest(&content)),
                name,
            });
        }
        // Rates are informative; a vehicle that rejects one query still has a
        // complete parameter and script snapshot.
        let mut intervals = Vec::with_capacity(SNAPSHOT_STREAMS.len());
        for message in SNAPSHOT_STREAMS {
            intervals.push(match source.read_message_interval(message).await {
                Ok(reply) => json!({
                    "message": message,
                    "interval_us": reply["interval_us"],
                    "rate_hz": reply["rate_hz"],
                }),
                Err(error) => json!({ "message": message, "error": error }),
            });
        }
        let mut details = Map::new();
        details.insert("firmware".to_owned(), firmware);
        details.insert("message_intervals".to_owned(), Value::Array(intervals));
        Ok(details)
    }
    .await;
    match result {
        Ok(details) => {
            status.state = SnapshotState::Complete;
            status.completed_at_ns = Some(clock.now_ns());
            if let Err(error) = write_snapshot(directory, &status, details).await {
                status.state = SnapshotState::Failed;
                status.error = Some(error);
            }
            status
        }
        Err(error) => failed_snapshot(directory, error, clock).await,
    }
}

async fn failed_snapshot(
    directory: &Path,
    error: String,
    clock: &crate::clock::UtcClock,
) -> SnapshotStatus {
    let status = SnapshotStatus {
        state: SnapshotState::Failed,
        error: Some(error),
        completed_at_ns: Some(clock.now_ns()),
        ..SnapshotStatus::capturing()
    };
    if let Err(error) = write_snapshot(directory, &status, Map::new()).await {
        tracing::warn!(%error, "could not record failed experiment snapshot");
    }
    status
}

/// Writes `snapshot.json`: the status plus `firmware` and `message_intervals`
/// when they were captured.
async fn write_snapshot(
    directory: &Path,
    status: &SnapshotStatus,
    details: Map<String, Value>,
) -> Result<(), String> {
    let mut document = serde_json::to_value(status).expect("snapshot is serializable");
    let object = document
        .as_object_mut()
        .expect("snapshot status is an object");
    object.insert("firmware".to_owned(), Value::Null);
    object.insert("message_intervals".to_owned(), Value::Null);
    object.extend(details);
    object.insert(
        "parameters_file".to_owned(),
        json!(status.parameter_count.map(|_| PARAMETERS_FILE)),
    );
    let bytes = serde_json::to_vec_pretty(&document).expect("snapshot is serializable");
    write_file(&directory.join(SNAPSHOT_FILE), &bytes).await
}
