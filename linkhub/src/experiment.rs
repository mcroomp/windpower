//! Operator experiments: a named journal window saved into its own directory.
//!
//! Starting creates `<directory>/<UTC start>_<slug>_<id>/` holding
//! `experiment.txt` (the details entered at start) and journals an
//! `experiment.started` diagnostic marker. It then captures, in the
//! background, the vehicle's firmware version, the packed parameter table
//! (`param.pck`, decoded into `parameters.json`) and every Lua script under
//! `/APM/scripts` (into `scripts/`), summarised in `snapshot.json` and on the
//! active experiment's `snapshot` status. Stopping journals
//! `experiment.stopped` and streams every journal record between the two
//! markers (inclusive) into `mavlog.json` in that directory. The active
//! experiment lives in memory; a LinkHub restart ends it without writing
//! `mavlog.json`, but the run journal still holds the records.
//!
//! Phone cameras register independently of experiments with periodic
//! heartbeats; a phone seen within [`CAMERA_TIMEOUT`] is listed as connected.
//! While an experiment runs, each phone uploads its recording as ordered
//! chunks appended to `video-<stream>.<ext>` in the experiment directory.
//! After stop, each new fragment resets [`VIDEO_UPLOAD_IDLE_TIMEOUT`].
//! FFmpeg remuxes completed recordings without re-encoding
//! to write duration and seek indexes.

use crate::{
    journal::{JournalError, JournalHandle},
    records::{DiagnosticEvent, DiagnosticLevel, SCHEMA_VERSION, format_cursor},
};
use finalization::{ArtifactState, ExperimentFinalization};
use serde::Serialize;
use serde_json::{Map, Value, json};
use std::{
    collections::BTreeMap,
    net::IpAddr,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicU64, Ordering},
    },
    time::Instant,
};
use tokio::fs;
use uuid::Uuid;

mod artifacts;
mod camera;
mod finalization;
mod gopro;
mod gopro_camera;
mod gopro_task;
mod journal_task;
mod onboard_logs_task;
mod phone_task;
mod snapshot;
mod vehicle;

pub use camera::{
    CAMERA_TIMEOUT, CameraCapture, CameraPhone, VIDEO_UPLOAD_IDLE_TIMEOUT, VideoStream,
};
pub use gopro::GoProConfig;
use journal_task::JournalTask;
pub use onboard_logs_task::OnboardLogProgress;
pub use snapshot::{SnapshotState, SnapshotStatus};
pub use vehicle::ExperimentVehicle;

const FILE_SCHEMA_VERSION: u16 = 1;
const MAX_NAME_CHARS: usize = 200;
const MAX_DESCRIPTION_CHARS: usize = 10_000;
const MAX_SLUG_CHARS: usize = 48;
const DETAILS_FILE: &str = "experiment.txt";
const MAVLOG_FILE: &str = "mavlog.json";
const MAX_MARK_CHARS: usize = 200;
const MAX_PROFILE_CHARS: usize = 40;

/// Where experiments are saved and how phones reach the camera page.
#[derive(Clone, Debug)]
pub struct ExperimentConfig {
    pub directory: PathBuf,
    pub camera: Option<CameraConfig>,
    pub time_synchronizer: Arc<dyn crate::clock::TimeSynchronizer>,
    pub gopro: Option<GoProConfig>,
}

#[derive(Clone, Copy, Debug)]
pub struct CameraConfig {
    pub address: IpAddr,
    pub http_port: u16,
    pub https_port: Option<u16>,
}

#[derive(Clone, Debug, Serialize)]
pub struct ActiveExperiment {
    pub id: Uuid,
    pub stopping: bool,
    pub name: String,
    pub description: String,
    pub run_id: Uuid,
    pub started_at_ns: u64,
    pub elapsed_ns: u64,
    pub clock_sync: crate::clock::ClockSynchronization,
    pub start_cursor: String,
    pub directory: PathBuf,
    /// The client's telemetry profile when it started the experiment.
    pub telemetry_profile: Option<String>,
    /// Vehicle configuration captured when the experiment started.
    pub snapshot: SnapshotStatus,
    /// Onboard logs present at the start; logs new or grown since are saved at stop.
    #[serde(skip)]
    onboard_logs_at_start: Result<Vec<(u16, u32)>, String>,
    #[serde(skip)]
    start_sequence: u64,
    #[serde(skip)]
    started_instant: Instant,
}

#[derive(Clone, Debug, Serialize)]
pub struct SavedExperiment {
    pub experiment: ActiveExperiment,
    pub stopped_at_ns: u64,
    pub end_cursor: String,
    pub record_count: u64,
    pub path: PathBuf,
}

#[derive(Debug, thiserror::Error)]
pub enum ExperimentError {
    #[error("experiment name is required")]
    MissingName,
    #[error("experiment name must not exceed {MAX_NAME_CHARS} characters")]
    NameTooLong,
    #[error("experiment description must not exceed {MAX_DESCRIPTION_CHARS} characters")]
    DescriptionTooLong,
    #[error("telemetry profile must not exceed {MAX_PROFILE_CHARS} characters")]
    ProfileTooLong,
    #[error("mark label is required")]
    MissingLabel,
    #[error("mark label must not exceed {MAX_MARK_CHARS} characters")]
    LabelTooLong,
    #[error("experiment {0:?} is already running")]
    AlreadyRunning(String),
    #[error("no experiment is running")]
    NotRunning,
    #[error("experiment changed; start the motor explicitly in the current experiment")]
    Changed,
    #[error("experiment is stopping; motor starts and renewals are locked")]
    Stopping,
    #[error("{0}")]
    Artifact(String),
    #[error(transparent)]
    Journal(#[from] JournalError),
    #[error("{0}")]
    InvalidVideo(String),
    #[error("{0}")]
    VideoOutOfOrder(String),
    #[error("experiment {0} is not accepting video")]
    VideoClosed(Uuid),
    #[error("could not finalize video {path}: {message}")]
    VideoFinalize { path: PathBuf, message: String },
    #[error("could not write experiment file {path}: {source}")]
    Write {
        path: PathBuf,
        source: std::io::Error,
    },
}

pub struct ExperimentStore {
    directory: PathBuf,
    journal: JournalHandle,
    snapshot: snapshot::SnapshotCapture,
    time_synchronizer: Arc<dyn crate::clock::TimeSynchronizer>,
    active: Arc<Mutex<Option<ActiveExperiment>>>,
    /// Serializes start/stop so a slow save cannot race a new start.
    operation: tokio::sync::Mutex<()>,
    marker_sequence: Arc<AtomicU64>,
    pub cameras: Arc<camera::PhoneCameras>,
    pub recorder: Arc<gopro_camera::GoProRecorder>,
    pub artifacts: artifacts::ExperimentArtifacts,
    saved: Mutex<BTreeMap<Uuid, SavedExperiment>>,
    stop_windows: Mutex<BTreeMap<Uuid, (u64, u64)>>,
}

impl ExperimentStore {
    pub fn begin_stopping(&self, id: Uuid) -> Result<(), ExperimentError> {
        let mut active = self.lock_active();
        let experiment = active.as_mut().ok_or(ExperimentError::NotRunning)?;
        if experiment.id != id {
            return Err(ExperimentError::Changed);
        }
        experiment.stopping = true;
        Ok(())
    }

    /// Without a `snapshot_source` every experiment's snapshot fails, so
    /// clients that gate on it refuse arm and motor actions.
    #[must_use]
    pub fn new(
        directory: PathBuf,
        journal: JournalHandle,
        snapshot_source: Option<Arc<dyn ExperimentVehicle>>,
        time_synchronizer: Arc<dyn crate::clock::TimeSynchronizer>,
    ) -> Self {
        let sequence = Arc::new(AtomicU64::new(0));
        let cameras = Arc::new(camera::PhoneCameras::new(journal.clone()));
        let recorder = Arc::new(gopro_camera::GoProRecorder::new(None));
        let artifacts = artifacts::ExperimentArtifacts::new(
            directory.clone(),
            journal.clone(),
            snapshot_source.clone(),
            sequence.clone(),
            cameras.clone(),
            recorder.clone(),
        );
        Self {
            directory,
            journal: journal.clone(),
            snapshot: snapshot::SnapshotCapture::new(snapshot_source, journal, sequence.clone()),
            time_synchronizer,
            active: Arc::new(Mutex::new(None)),
            operation: tokio::sync::Mutex::new(()),
            marker_sequence: sequence,
            cameras,
            recorder,
            artifacts,
            saved: Mutex::new(BTreeMap::new()),
            stop_windows: Mutex::new(BTreeMap::new()),
        }
    }

    pub fn with_gopro(mut self, config: Option<GoProConfig>) -> Self {
        self.recorder = Arc::new(gopro_camera::GoProRecorder::new(config));
        self.artifacts.recorder = self.recorder.clone();
        self
    }

    pub fn saved(&self, id: Uuid) -> Option<SavedExperiment> {
        self.saved
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .get(&id)
            .cloned()
    }

    #[must_use]
    pub fn active(&self) -> Option<ActiveExperiment> {
        self.lock_active().clone().map(|mut active| {
            active.elapsed_ns = u64::try_from(active.started_instant.elapsed().as_nanos())
                .expect("experiment duration fits nanoseconds");
            active
        })
    }

    pub async fn start(
        &self,
        name: &str,
        description: &str,
        telemetry_profile: Option<&str>,
    ) -> Result<ActiveExperiment, ExperimentError> {
        let name = name.trim();
        let description = description.trim();
        let telemetry_profile = telemetry_profile
            .map(str::trim)
            .filter(|profile| !profile.is_empty());
        if name.is_empty() {
            return Err(ExperimentError::MissingName);
        }
        if name.chars().count() > MAX_NAME_CHARS {
            return Err(ExperimentError::NameTooLong);
        }
        if description.chars().count() > MAX_DESCRIPTION_CHARS {
            return Err(ExperimentError::DescriptionTooLong);
        }
        if telemetry_profile.is_some_and(|profile| profile.chars().count() > MAX_PROFILE_CHARS) {
            return Err(ExperimentError::ProfileTooLong);
        }
        let _operation = self.operation.lock().await;
        if let Some(active) = self.active() {
            return Err(ExperimentError::AlreadyRunning(active.name));
        }
        self.artifacts.ensure_resources_free().await?;
        let clock_sync = match self.time_synchronizer.synchronize().await {
            Ok(sample) => {
                let status = self.journal.clock().synchronize(&sample);
                tracing::info!(?status, "experiment UTC synchronized");
                status
            }
            Err(error) => {
                tracing::warn!(%error, "experiment clock synchronization failed; arming and motor starts locked");
                crate::clock::ClockSynchronization::Failed { error }
            }
        };
        let id = Uuid::new_v4();
        let started_instant = Instant::now();
        let started_at_ns = self.journal.now_ns();
        let run_id = self.journal.run_id();
        let directory = self.directory.join(directory_name(id, name, started_at_ns));
        create_experiment_directory(
            &self.directory,
            &directory,
            &details_text(
                id,
                name,
                description,
                run_id,
                started_at_ns,
                telemetry_profile,
                &clock_sync,
            ),
        )
        .await?;
        let mut fields = Map::new();
        fields.insert("experiment_id".to_owned(), json!(id));
        fields.insert("name".to_owned(), json!(name));
        fields.insert("description".to_owned(), json!(description));
        fields.insert("directory".to_owned(), json!(directory));
        fields.insert("telemetry_profile".to_owned(), json!(telemetry_profile));
        fields.insert("clock_sync".to_owned(), json!(clock_sync));
        let marker = self
            .journal
            .append_diagnostic(marker(
                &self.journal,
                &self.marker_sequence,
                id,
                if clock_sync.synchronized() {
                    DiagnosticLevel::Info
                } else {
                    DiagnosticLevel::Warning
                },
                "experiment.started",
                format!("Experiment {name:?} started"),
                fields,
            ))
            .await;
        let start_sequence = match marker {
            Ok(record) => record.sequence,
            Err(error) => {
                let _ = fs::remove_dir_all(&directory).await;
                return Err(error.into());
            }
        };
        let experiment = ActiveExperiment {
            id,
            stopping: false,
            name: name.to_owned(),
            description: description.to_owned(),
            run_id,
            started_at_ns,
            elapsed_ns: 0,
            clock_sync,
            start_cursor: format_cursor(start_sequence),
            directory,
            telemetry_profile: telemetry_profile.map(str::to_owned),
            snapshot: SnapshotStatus::capturing(),
            onboard_logs_at_start: Err("not listed yet".to_owned()),
            start_sequence,
            started_instant,
        };
        self.cameras.begin(id, experiment.directory.clone()).await;
        if let Err(error) = self.artifacts.track(&experiment).await {
            self.cameras.end().await;
            return Err(error);
        }
        *self.lock_active() = Some(experiment.clone());
        self.recorder.start(&experiment).await;
        self.snapshot.start(&experiment, self.active.clone());
        Ok(experiment)
    }

    /// Journals a labelled `experiment.mark` event so analysis can split the
    /// experiment into named segments.
    pub async fn mark(&self, label: &str) -> Result<Value, ExperimentError> {
        let label = label.trim();
        if label.is_empty() {
            return Err(ExperimentError::MissingLabel);
        }
        if label.chars().count() > MAX_MARK_CHARS {
            return Err(ExperimentError::LabelTooLong);
        }
        let experiment = self.active().ok_or(ExperimentError::NotRunning)?;
        let mut fields = Map::new();
        fields.insert("experiment_id".to_owned(), json!(experiment.id));
        fields.insert("label".to_owned(), json!(label));
        let record = self
            .journal
            .append_diagnostic(marker(
                &self.journal,
                &self.marker_sequence,
                experiment.id,
                DiagnosticLevel::Info,
                "experiment.mark",
                format!("Mark: {label}"),
                fields,
            ))
            .await?;
        Ok(json!({
            "label": label,
            "cursor": format_cursor(record.sequence),
            "elapsed_s": experiment.started_instant.elapsed().as_secs_f64(),
        }))
    }

    /// Writes the experiment log, then clears the active experiment. On a
    /// write failure the experiment stays active so the caller can retry.
    pub async fn stop(&self) -> Result<SavedExperiment, ExperimentError> {
        let _operation = self.operation.lock().await;
        self.stop_locked().await
    }

    async fn stop_locked(&self) -> Result<SavedExperiment, ExperimentError> {
        let experiment = self.active().ok_or(ExperimentError::NotRunning)?;
        let window = self
            .stop_windows
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .get(&experiment.id)
            .copied();
        let stopped_at_ns = window.map_or_else(|| self.journal.now_ns(), |window| window.0);
        let mut fields = Map::new();
        fields.insert("experiment_id".to_owned(), json!(experiment.id));
        fields.insert("name".to_owned(), json!(experiment.name));
        let end_sequence = if let Some((_, end_sequence)) = window {
            end_sequence
        } else {
            self.journal
                .append_diagnostic(marker(
                    &self.journal,
                    &self.marker_sequence,
                    experiment.id,
                    DiagnosticLevel::Info,
                    "experiment.stopped",
                    format!("Experiment {:?} stopped", experiment.name),
                    fields,
                ))
                .await?
                .sequence
        };
        self.stop_windows
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .insert(experiment.id, (stopped_at_ns, end_sequence));
        let path = experiment.directory.join(MAVLOG_FILE);
        self.artifacts.freeze();
        self.artifacts.track(&experiment).await?;
        let header = json!({
            "schema_version": FILE_SCHEMA_VERSION,
            "experiment": {
                "id": experiment.id,
                "name": experiment.name,
                "description": experiment.description,
                "run_id": experiment.run_id,
                "started_at_ns": experiment.started_at_ns,
                "stopped_at_ns": stopped_at_ns,
                "start_cursor": experiment.start_cursor,
                "end_cursor": format_cursor(end_sequence),
                "snapshot": experiment.snapshot,
                "telemetry_profile": experiment.telemetry_profile,
                "clock_sync": experiment.clock_sync,
                "elapsed_ns": experiment.elapsed_ns,
            },
        });
        let count = Arc::new(AtomicU64::new(0));
        let outcome = self
            .artifacts
            .status
            .execute(
                experiment.id,
                Arc::new(JournalTask {
                    journal: self.journal.clone(),
                    path: path.clone(),
                    header,
                    first_sequence: experiment.start_sequence,
                    last_sequence: end_sequence,
                    count: count.clone(),
                }),
            )
            .await
            .map_err(ExperimentError::Artifact)?;
        if outcome.state == ArtifactState::Failed {
            for mut task in self
                .artifacts
                .status
                .get(experiment.id)
                .await
                .map_err(ExperimentError::Artifact)?
                .tasks
            {
                if task.id != "journal" {
                    task.state = ArtifactState::Skipped;
                    task.phase = "Not started: retry the journal save first".into();
                    self.artifacts
                        .status
                        .set_task(experiment.id, task)
                        .await
                        .map_err(ExperimentError::Artifact)?;
                }
            }
            return Err(ExperimentError::Artifact(
                outcome
                    .error
                    .unwrap_or_else(|| "Journal save failed".into()),
            ));
        }
        let record_count = count.load(Ordering::Relaxed);
        self.cameras.end().await;
        *self.lock_active() = None;
        let saved = SavedExperiment {
            experiment: experiment.clone(),
            stopped_at_ns,
            end_cursor: format_cursor(end_sequence),
            record_count,
            path,
        };
        self.saved
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .insert(experiment.id, saved.clone());
        self.artifacts.dispatch(&experiment);
        Ok(saved)
    }

    pub async fn retry_artifacts(
        &self,
        id: Uuid,
    ) -> Result<ExperimentFinalization, ExperimentError> {
        let _operation = self.operation.lock().await;
        if self
            .active()
            .is_some_and(|active| active.id == id && active.stopping)
        {
            self.stop_locked().await?;
            return self
                .artifacts
                .status
                .get(id)
                .await
                .map_err(ExperimentError::Artifact);
        }
        if self.active().is_some() {
            return Err(ExperimentError::Artifact(
                "Stop the active experiment before retrying artifacts".into(),
            ));
        }
        self.artifacts.retry(id).await
    }

    fn lock_active(&self) -> MutexGuard<'_, Option<ActiveExperiment>> {
        self.active
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }
}

fn marker(
    journal: &JournalHandle,
    sequence: &AtomicU64,
    experiment_id: Uuid,
    level: DiagnosticLevel,
    event: &str,
    message: String,
    fields: Map<String, Value>,
) -> DiagnosticEvent {
    DiagnosticEvent {
        schema_version: SCHEMA_VERSION,
        run_id: journal.run_id(),
        source: "linkhub".to_owned(),
        source_instance: "linkhub-experiment".to_owned(),
        source_sequence: sequence.fetch_add(1, Ordering::Relaxed) + 1,
        source_wall_time_ns: journal.now_ns(),
        source_monotonic_ns: None,
        sim_time_ns: None,
        sim_time_quality: None,
        level,
        category: "experiment".to_owned(),
        event: event.to_owned(),
        message,
        correlation_id: Some(experiment_id),
        causation_id: None,
        fields,
        related_records: Vec::new(),
    }
}

async fn write_file(path: &Path, content: &[u8]) -> Result<(), String> {
    fs::write(path, content)
        .await
        .map_err(|error| format!("write {}: {error}", path.display()))
}

fn directory_name(id: Uuid, name: &str, started_at_ns: u64) -> String {
    let id = id.simple().to_string();
    format!("{}_{}_{}", utc_stamp(started_at_ns), slug(name), &id[..8])
}

fn details_text(
    id: Uuid,
    name: &str,
    description: &str,
    run_id: Uuid,
    started_at_ns: u64,
    telemetry_profile: Option<&str>,
    clock_sync: &crate::clock::ClockSynchronization,
) -> String {
    let description = if description.is_empty() {
        "(none)"
    } else {
        description
    };
    let clock_detail = match clock_sync {
        crate::clock::ClockSynchronization::Synchronized {
            server,
            offset_ns,
            round_trip_ns,
            ..
        } => format!(
            "synchronized with {server}; offset {:.3} milliseconds; round trip {:.3} milliseconds",
            *offset_ns as f64 / 1e6,
            *round_trip_ns as f64 / 1e6
        ),
        crate::clock::ClockSynchronization::Failed { error } => {
            format!("FAILED: {error}; arming and motor starts locked")
        }
    };
    format!(
        "Name: {name}\nStarted (UTC): {}\nExperiment ID: {id}\nLinkHub run ID: {run_id}\nTelemetry profile: {}\nClock: {clock_detail}\n\nWhat is being tested:\n{description}\n",
        utc_iso(started_at_ns),
        telemetry_profile.unwrap_or("(not reported)"),
    )
}

/// Creates the experiment directory and its details file. `create_dir`
/// (not `_all`) on the leaf refuses to reuse an existing directory.
async fn create_experiment_directory(
    root: &Path,
    directory: &Path,
    details: &str,
) -> Result<(), ExperimentError> {
    let write_error = |path: &Path| {
        let path = path.to_owned();
        move |source| ExperimentError::Write { path, source }
    };
    fs::create_dir_all(root).await.map_err(write_error(root))?;
    fs::create_dir(directory)
        .await
        .map_err(write_error(directory))?;
    let details_path = directory.join(DETAILS_FILE);
    if let Err(error) = fs::write(&details_path, details).await {
        let _ = fs::remove_dir_all(directory).await;
        return Err(write_error(&details_path)(error));
    }
    Ok(())
}

fn slug(name: &str) -> String {
    let mut slug = String::new();
    for character in name.chars() {
        if character.is_ascii_alphanumeric() {
            slug.push(character.to_ascii_lowercase());
        } else if !slug.is_empty() && !slug.ends_with('-') {
            slug.push('-');
        }
        if slug.len() >= MAX_SLUG_CHARS {
            break;
        }
    }
    let slug = slug.trim_end_matches('-');
    if slug.is_empty() {
        "experiment".to_owned()
    } else {
        slug.to_owned()
    }
}

fn utc_stamp(wall_time_ns: u64) -> String {
    let (year, month, day, hour, minute, second) = utc_parts(wall_time_ns);
    format!("{year:04}{month:02}{day:02}T{hour:02}{minute:02}{second:02}Z")
}

fn utc_iso(wall_time_ns: u64) -> String {
    let (year, month, day, hour, minute, second) = utc_parts(wall_time_ns);
    format!("{year:04}-{month:02}-{day:02}T{hour:02}:{minute:02}:{second:02}Z")
}

fn utc_parts(wall_time_ns: u64) -> (i64, u32, u32, u64, u64, u64) {
    let seconds = wall_time_ns / 1_000_000_000;
    let (year, month, day) = civil_from_days((seconds / 86_400) as i64);
    let second_of_day = seconds % 86_400;
    (
        year,
        month,
        day,
        second_of_day / 3_600,
        second_of_day % 3_600 / 60,
        second_of_day % 60,
    )
}

/// Proleptic Gregorian date for days since 1970-01-01 (H. Hinnant's algorithm).
fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let shifted = days + 719_468;
    let era = shifted.div_euclid(146_097);
    let day_of_era = shifted.rem_euclid(146_097);
    let year_of_era =
        (day_of_era - day_of_era / 1_460 + day_of_era / 36_524 - day_of_era / 146_096) / 365;
    let day_of_year = day_of_era - (365 * year_of_era + year_of_era / 4 - year_of_era / 100);
    let month_index = (5 * day_of_year + 2) / 153;
    let day = (day_of_year - (153 * month_index + 2) / 5 + 1) as u32;
    let month = if month_index < 10 {
        month_index + 3
    } else {
        month_index - 9
    } as u32;
    let year = year_of_era + era * 400 + i64::from(month <= 2);
    (year, month, day)
}

#[cfg(test)]
mod tests;
