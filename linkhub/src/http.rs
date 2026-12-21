use std::{collections::HashMap, path::PathBuf, sync::Arc, time::Duration};

use axum::{
    Json, Router,
    body::{Body, Bytes},
    extract::{DefaultBodyLimit, Path, Query, State},
    http::{
        HeaderMap, HeaderValue, StatusCode,
        header::{CACHE_CONTROL, CONTENT_TYPE},
    },
    response::{Html, IntoResponse, Response},
    routing::get,
};
use base64::{Engine as _, engine::general_purpose::STANDARD as BASE64};
use mavlink_protocol::codec::{dialect::MavCmd, json as dialect_json};
use qrcode::QrCode;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::{io::AsyncReadExt, time::Instant};
use tower_http::{services::ServeDir, set_header::SetResponseHeaderLayer};
use uuid::Uuid;

use crate::{
    csv_ingest::{CsvBatchResult, CsvError, CsvMapping, CsvStore, MAX_CSV_BYTES},
    experiment::{
        CameraCapture, CameraConfig, ExperimentConfig, ExperimentError, ExperimentStore,
        ExperimentVehicle,
    },
    journal::{JournalError, JournalHandle, TimeWindow},
    mavlink::{LinkError, LinkStatus, MavlinkLinkHandle},
    motor::{MotorDirection, MotorError, MotorHandle},
    operations::MavlinkOperations,
    protocol::client::{OperationError, ParameterSetting, ParameterValue},
    records::{
        DiagnosticEvent, DiagnosticLevel, JournalRecord, RecordPayload, SimClock, format_cursor,
    },
    transfer::{CancelResult, ContentError, TransferInfo, TransferRegistry},
};

/// Phones upload a few seconds of video per chunk; this leaves ample headroom.
const MAX_VIDEO_CHUNK_BYTES: usize = 64 * 1024 * 1024;

#[derive(Clone)]
pub struct AppState {
    journal: JournalHandle,
    link: Option<MavlinkLinkHandle>,
    operations: Option<MavlinkOperations>,
    motor: Option<MotorHandle>,
    experiments: Option<Arc<ExperimentStore>>,
    motor_experiment_operation: Arc<tokio::sync::Mutex<()>>,
    camera: Option<CameraConfig>,
    csv: Option<Arc<CsvStore>>,
}

fn collapse_state_records(records: Vec<JournalRecord>) -> Vec<JournalRecord> {
    let mut collapsed: Vec<Option<JournalRecord>> = Vec::with_capacity(records.len());
    let mut state_positions = HashMap::new();
    for record in records {
        let key = match &record.payload {
            RecordPayload::MavlinkFrame(frame) => frame.state_key(),
            RecordPayload::Diagnostic(_) => None,
        };
        if let Some(key) = key
            && let Some(previous) = state_positions.insert(key, collapsed.len())
        {
            collapsed[previous] = None;
        }
        collapsed.push(Some(record));
    }
    collapsed.into_iter().flatten().collect()
}

#[derive(Debug, thiserror::Error)]
enum ApiError {
    #[error("{0}")]
    BadRequest(String),
    #[error("{0}")]
    NotFound(String),
    #[error("{0}")]
    Conflict(String),
    #[error("{0}")]
    Gone(String),
    #[error(transparent)]
    Journal(#[from] JournalError),
    #[error(transparent)]
    Link(#[from] LinkError),
    #[error(transparent)]
    Operation(#[from] OperationError),
    #[error(transparent)]
    Motor(#[from] MotorError),
    #[error(transparent)]
    Experiment(#[from] ExperimentError),
    #[error(transparent)]
    Csv(#[from] CsvError),
    /// The caller's `expected_generation` no longer matches LinkHub's live
    /// generation: the service restarted, the serial link reconnected, or
    /// the vehicle rebooted since the caller captured its baseline. A
    /// multi-step sequence polling for a state transition (e.g. confirming
    /// arm/disarm) should abort rather than keep trusting this link.
    #[error("LinkHub generation changed ({expected} -> {current})")]
    GenerationChanged {
        expected: String,
        current: String,
        cursor: String,
    },
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        let (status, code) = match self {
            Self::BadRequest(_) => (StatusCode::BAD_REQUEST, "invalid_request"),
            Self::NotFound(_) => (StatusCode::NOT_FOUND, "not_found"),
            Self::Conflict(_) => (StatusCode::CONFLICT, "not_ready"),
            Self::Gone(_) => (StatusCode::GONE, "content_gone"),
            Self::Journal(_) => (StatusCode::SERVICE_UNAVAILABLE, "journal_unavailable"),
            Self::Link(_) => (StatusCode::SERVICE_UNAVAILABLE, "link_unavailable"),
            Self::Operation(OperationError::Invalid(_)) => {
                (StatusCode::BAD_REQUEST, "invalid_operation")
            }
            Self::Operation(OperationError::NotFound(_)) => (StatusCode::NOT_FOUND, "not_found"),
            Self::Operation(OperationError::Timeout) => {
                (StatusCode::GATEWAY_TIMEOUT, "operation_timeout")
            }
            Self::Operation(OperationError::MavFtp(_))
            | Self::Operation(OperationError::FtpRead(_))
            | Self::Operation(OperationError::DataFlash(_)) => {
                (StatusCode::BAD_GATEWAY, "mavlink_transfer_failed")
            }
            Self::Operation(_) => (StatusCode::SERVICE_UNAVAILABLE, "operation_failed"),
            Self::Motor(
                MotorError::InvalidSpeed
                | MotorError::InvalidDirection
                | MotorError::InvalidTimeout { .. },
            ) => (StatusCode::BAD_REQUEST, "invalid_motor_command"),
            Self::Motor(MotorError::Stopping) => (StatusCode::CONFLICT, "motor_stopping"),
            Self::Motor(MotorError::DeviceChanged) => {
                (StatusCode::CONFLICT, "motor_device_changed")
            }
            Self::Motor(MotorError::ConnectionChanged) => {
                (StatusCode::CONFLICT, "motor_connection_changed")
            }
            Self::Motor(_) => (StatusCode::SERVICE_UNAVAILABLE, "motor_unavailable"),
            Self::Experiment(
                ExperimentError::MissingName
                | ExperimentError::NameTooLong
                | ExperimentError::DescriptionTooLong
                | ExperimentError::ProfileTooLong,
            ) => (StatusCode::BAD_REQUEST, "invalid_experiment"),
            Self::Experiment(ExperimentError::MissingLabel | ExperimentError::LabelTooLong) => {
                (StatusCode::BAD_REQUEST, "invalid_mark")
            }
            Self::Experiment(ExperimentError::AlreadyRunning(_)) => {
                (StatusCode::CONFLICT, "experiment_running")
            }
            Self::Experiment(ExperimentError::NotRunning) => {
                (StatusCode::CONFLICT, "experiment_not_running")
            }
            Self::Experiment(ExperimentError::Changed) => {
                (StatusCode::CONFLICT, "experiment_changed")
            }
            Self::Experiment(ExperimentError::Stopping) => {
                (StatusCode::CONFLICT, "experiment_stopping")
            }
            Self::Experiment(ExperimentError::InvalidVideo(_)) => {
                (StatusCode::BAD_REQUEST, "invalid_video")
            }
            Self::Experiment(ExperimentError::VideoOutOfOrder(_)) => {
                (StatusCode::CONFLICT, "video_out_of_order")
            }
            Self::Experiment(ExperimentError::VideoClosed(_)) => {
                (StatusCode::CONFLICT, "experiment_closed")
            }
            Self::Experiment(ExperimentError::VideoFinalize { .. }) => {
                (StatusCode::INTERNAL_SERVER_ERROR, "video_finalize_failed")
            }
            Self::Experiment(_) => (StatusCode::INTERNAL_SERVER_ERROR, "experiment_save_failed"),
            Self::Csv(CsvError::Invalid(_)) => (StatusCode::BAD_REQUEST, "invalid_csv"),
            Self::Csv(CsvError::Journal(_)) => {
                (StatusCode::SERVICE_UNAVAILABLE, "journal_unavailable")
            }
            Self::GenerationChanged { .. } => (StatusCode::CONFLICT, "generation_changed"),
        };
        let mut body = json!({
            "error": code,
            "message": self.to_string(),
        });
        if let Self::GenerationChanged {
            expected,
            current,
            cursor,
        } = &self
        {
            let object = body.as_object_mut().expect("body is an object");
            object.insert(
                "expected_generation".to_owned(),
                Value::String(expected.clone()),
            );
            object.insert(
                "current_generation".to_owned(),
                Value::String(current.clone()),
            );
            object.insert("cursor".to_owned(), Value::String(cursor.clone()));
        }
        (status, Json(body)).into_response()
    }
}

pub fn router(journal: JournalHandle, link: Option<MavlinkLinkHandle>) -> Router {
    router_with_motor(journal, link, None)
}

pub fn router_with_motor(
    journal: JournalHandle,
    link: Option<MavlinkLinkHandle>,
    motor: Option<MotorHandle>,
) -> Router {
    router_with_motor_and_static(journal, link, motor, None, None, false, None)
}

/// `experiments` enables `/v1/experiment`; experiment directories are created there.
pub fn router_with_motor_and_static(
    journal: JournalHandle,
    link: Option<MavlinkLinkHandle>,
    motor: Option<MotorHandle>,
    experiments: Option<ExperimentConfig>,
    static_dir: Option<PathBuf>,
    no_cache: bool,
    csv_mapping: Option<CsvMapping>,
) -> Router {
    let operations = link
        .clone()
        .map(|link| MavlinkOperations::new(link, TransferRegistry::new(journal.clone())));
    let camera = experiments.as_ref().and_then(|config| config.camera);
    let experiments = experiments.map(|config| {
        let snapshot_source = operations
            .clone()
            .map(|operations| Arc::new(operations) as Arc<dyn ExperimentVehicle>);
        Arc::new(
            ExperimentStore::new(
                config.directory,
                journal.clone(),
                snapshot_source,
                config.time_synchronizer,
            )
            .with_gopro(config.gopro),
        )
    });
    let router = Router::new()
        .route("/health/live", get(live))
        .route("/health/ready", get(ready))
        .route("/v1/status", get(status))
        .route(
            "/v1/csv",
            get(csv_status)
                .post(ingest_csv)
                .layer(DefaultBodyLimit::max(MAX_CSV_BYTES)),
        )
        .route("/v1/records", get(records))
        .route("/v1/journal/flush", axum::routing::post(flush_journal))
        .route(
            "/v1/diagnostics/events",
            get(diagnostic_events).post(ingest_diagnostics),
        )
        .route(
            "/v1/mavlink/frames",
            get(mavlink_frames).post(send_mavlink_frame),
        )
        .route(
            "/v1/mavlink/messages",
            get(mavlink_messages).post(send_mavlink_message),
        )
        .route("/v1/mavlink/commands", axum::routing::post(execute_command))
        .route(
            "/v1/mavlink/message-requests",
            axum::routing::post(request_message),
        )
        .route("/v1/mavlink/version", get(autopilot_version))
        .route("/v1/mavlink/capabilities", get(capabilities))
        .route("/v1/mavlink/components", get(components))
        .route(
            "/v1/mavlink/parameters",
            get(list_parameters)
                .post(get_parameters)
                .put(set_parameters),
        )
        .route(
            "/v1/mavlink/parameters/{name}",
            get(get_parameter).put(set_parameter),
        )
        .route(
            "/v1/mavlink/message-rates",
            axum::routing::put(set_message_rates),
        )
        .route(
            "/v1/mavlink/message-rates/{message}",
            get(get_message_interval),
        )
        .route(
            "/v1/mavlink/files",
            get(files).put(upload_file).delete(remove_file),
        )
        .route(
            "/v1/mavlink/directories",
            axum::routing::post(create_directory),
        )
        .route("/v1/mavlink/logs", get(list_logs))
        .route(
            "/v1/mavlink/transfers",
            get(list_transfers).post(start_transfer),
        )
        .route(
            "/v1/mavlink/transfers/{id}",
            get(get_transfer).delete(cancel_transfer),
        )
        .route("/v1/mavlink/transfers/{id}/content", get(transfer_content))
        .route("/v1/motor", get(motor_status).put(set_motor))
        .route("/v1/motor/stop", axum::routing::post(stop_motor))
        .route("/v1/experiment", get(experiment_status))
        .route("/v1/experiment/finalization", get(latest_finalization))
        .route(
            "/v1/experiment/{id}/finalization",
            get(experiment_finalization),
        )
        .route(
            "/v1/experiment/{id}/finalization/retry",
            axum::routing::post(retry_finalization),
        )
        .route(
            "/v1/experiment/{id}/finalization/cancel",
            axum::routing::post(cancel_finalization),
        )
        .route(
            "/v1/experiment/{id}/finalization/acknowledge",
            axum::routing::post(acknowledge_finalization),
        )
        .route("/v1/experiment/{id}/files", get(experiment_files))
        .route("/v1/experiment/{id}/files/{*file}", get(experiment_file))
        .route(
            "/v1/experiment/start",
            axum::routing::post(start_experiment),
        )
        .route("/v1/experiment/stop", axum::routing::post(stop_experiment))
        .route(
            "/v1/experiment/prepare-stop",
            axum::routing::post(prepare_experiment_stop),
        )
        .route("/v1/experiment/mark", axum::routing::post(mark_experiment))
        .route("/v1/camera", get(camera_status))
        .route("/v1/camera/{stream}/preview", get(camera_preview))
        .route(
            "/v1/camera/{stream}",
            axum::routing::delete(camera_disconnect),
        )
        .route(
            "/v1/camera/{stream}/heartbeat",
            axum::routing::post(camera_heartbeat),
        )
        .route(
            "/v1/experiment/{id}/video/{stream}",
            axum::routing::post(upload_video_chunk)
                .layer(DefaultBodyLimit::max(MAX_VIDEO_CHUNK_BYTES)),
        )
        .route("/camera", get(camera_page))
        .route("/v1/mavlink/status", get(mavlink_status))
        .with_state(Arc::new(AppState {
            csv: csv_mapping.map(|mapping| Arc::new(CsvStore::new(journal.clone(), mapping))),
            journal,
            link,
            operations,
            motor,
            experiments,
            motor_experiment_operation: Arc::new(tokio::sync::Mutex::new(())),
            camera,
        }));
    let router = match static_dir {
        Some(directory) => {
            router.fallback_service(ServeDir::new(directory).append_index_html_on_directories(true))
        }
        None => router,
    };
    if !no_cache {
        return router;
    }
    router.layer(SetResponseHeaderLayer::overriding(
        CACHE_CONTROL,
        HeaderValue::from_static("no-store"),
    ))
}

async fn live() -> Json<Value> {
    Json(json!({"status": "live"}))
}

#[derive(Debug, Deserialize)]
struct CsvQuery {
    filename: String,
}

async fn csv_status(State(state): State<Arc<AppState>>) -> Json<Value> {
    match &state.csv {
        Some(csv) => Json(csv.status().await),
        None => Json(json!({
            "available": false, "columns": [], "rows_received": 0, "latest": null, "recent": [],
        })),
    }
}

async fn ingest_csv(
    State(state): State<Arc<AppState>>,
    Query(query): Query<CsvQuery>,
    headers: HeaderMap,
    body: Bytes,
) -> Result<Json<CsvBatchResult>, ApiError> {
    let csv = state
        .csv
        .as_ref()
        .ok_or_else(|| ApiError::Conflict("CSV mapping is not configured".to_owned()))?;
    let content_type = headers
        .get(CONTENT_TYPE)
        .and_then(|value| value.to_str().ok())
        .and_then(|value| value.split(';').next());
    if !content_type.is_some_and(|value| value.trim().eq_ignore_ascii_case("text/csv")) {
        return Err(ApiError::BadRequest(
            "Content-Type must be text/csv".to_owned(),
        ));
    }
    let body = std::str::from_utf8(&body)
        .map_err(|_| ApiError::BadRequest("CSV body must be UTF-8".to_owned()))?;
    Ok(Json(csv.ingest(&query.filename, body).await?))
}

async fn ready(State(state): State<Arc<AppState>>) -> Response {
    let Some(link) = &state.link else {
        return (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"status": "not_ready", "reason": "mavlink_not_configured"})),
        )
            .into_response();
    };
    let status = link.status();
    if status.connected && status.ready {
        Json(json!({"status": "ready"})).into_response()
    } else {
        (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({
                "status": "not_ready",
                "reason": status.error.unwrap_or_else(|| "awaiting_heartbeat".to_owned()),
            })),
        )
            .into_response()
    }
}

async fn status(State(state): State<Arc<AppState>>) -> Json<Value> {
    Json(json!({
        "service": "linkhub",
        "api_version": 1,
        "run_id": state.journal.run_id(),
        "cursor": format_cursor(state.journal.tail()),
        "mavlink": state.link.as_ref().map(MavlinkLinkHandle::status),
    }))
}

async fn flush_journal(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    state.journal.flush().await?;
    Ok(Json(json!({
        "cursor": format_cursor(state.journal.tail()),
    })))
}

/// LinkHub's opaque generation token: changes whenever the service restarts
/// (new `run_id`) or the MAVLink link is replaced (new `clock_epoch` from a
/// serial reconnect or vehicle reboot). Callers polling for a state
/// transition across multiple requests should discard that state, or abort
/// outright, when this token changes mid-sequence.
fn generation_token(run_id: Uuid, clock_epoch: u64) -> String {
    format!("v1:{run_id}:{clock_epoch}")
}

async fn mavlink_status(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    let status = state.link.as_ref().map_or_else(
        || LinkStatus {
            error: Some("MAVLink is not configured".to_owned()),
            ..LinkStatus::default()
        },
        MavlinkLinkHandle::status,
    );
    let (cursor, sim_clock) = state.journal.checkpoint().await?;
    let mut value = serde_json::to_value(status).expect("LinkStatus is serializable");
    let object = value
        .as_object_mut()
        .expect("LinkStatus serializes as an object");
    object.insert("cursor".to_owned(), Value::String(format_cursor(cursor)));
    object.insert(
        "sim_clock".to_owned(),
        serde_json::to_value(sim_clock).expect("SimClock is serializable"),
    );
    let clock_epoch = object["clock_epoch"].as_u64().unwrap_or_default();
    object.insert(
        "generation".to_owned(),
        Value::String(generation_token(state.journal.run_id(), clock_epoch)),
    );
    Ok(Json(value))
}

#[derive(Debug, Default, Deserialize)]
struct RecordQuery {
    after: Option<String>,
    last_ms: Option<u64>,
    classes: Option<String>,
    source: Option<String>,
    event: Option<String>,
    level: Option<DiagnosticLevel>,
    direction: Option<String>,
    message_ids: Option<String>,
    messages: Option<String>,
    #[serde(default)]
    wait_ms: u64,
    limit: Option<usize>,
}

const DEFAULT_MESSAGE_BATCH_LIMIT: usize = 1_000;
const MAX_MESSAGE_BATCH_LIMIT: usize = 10_000;
const MAX_JOURNAL_SCAN_RECORDS: usize = 10_000;
const MAX_MESSAGE_WAIT_MS: u64 = 30_000;
const MAX_MESSAGE_LAG_MS: u64 = 60_000;

#[derive(Debug, Default, Deserialize)]
struct MessageQuery {
    after: Option<String>,
    direction: Option<String>,
    message_ids: Option<String>,
    messages: Option<String>,
    #[serde(default)]
    wait_ms: u64,
    limit: Option<usize>,
    #[serde(default)]
    collapse: bool,
    max_lag_ms: Option<u64>,
    /// Generation token the caller captured before starting a multi-step
    /// sequence (e.g. confirming arm/disarm). If LinkHub's live generation
    /// no longer matches, the request fails with 409 `generation_changed`
    /// instead of returning a batch, so the caller can abort immediately
    /// rather than keep polling a link that is no longer trustworthy.
    expected_generation: Option<String>,
    /// Range-query bounds. Any of these selects a one-shot range scan.
    since_ns: Option<u64>,
    until_ns: Option<u64>,
    last_ms: Option<u64>,
    through: Option<String>,
    /// Comma-separated `field=value` pairs; values parse as JSON, else string.
    eq: Option<String>,
    /// Case-insensitive substring over the message name and decoded fields.
    contains: Option<String>,
}

impl MessageQuery {
    fn is_range(&self) -> bool {
        self.since_ns.is_some()
            || self.until_ns.is_some()
            || self.last_ms.is_some()
            || self.through.is_some()
    }
}

#[derive(Debug, Serialize)]
struct MessageBatch {
    records: Vec<Value>,
    next_cursor: String,
    next_clock: SimClock,
}

#[derive(Debug, Serialize)]
struct RecordBatch {
    records: Vec<Value>,
    next_cursor: String,
    next_clock: SimClock,
}

#[derive(Clone, Debug, Default)]
struct RecordFilter {
    diagnostics: bool,
    mavlink: bool,
    source: Option<String>,
    event: Option<String>,
    level: Option<DiagnosticLevel>,
    direction: Option<String>,
    message_ids: Option<Vec<u32>>,
    messages: Option<Vec<String>>,
    equal: Vec<(String, Value)>,
    contains: Option<String>,
}

impl RecordFilter {
    fn from_query(query: &RecordQuery) -> Result<Self, ApiError> {
        let mut filter = Self {
            diagnostics: true,
            mavlink: true,
            source: query.source.clone(),
            event: query.event.clone(),
            level: query.level,
            direction: query.direction.clone(),
            message_ids: None,
            messages: None,
            equal: Vec::new(),
            contains: None,
        };
        if let Some(classes) = &query.classes {
            filter.diagnostics = false;
            filter.mavlink = false;
            for class in classes.split(',').map(str::trim) {
                match class {
                    "diagnostic" | "diagnostic.event" => filter.diagnostics = true,
                    "mavlink" | "mavlink.frame" | "mavlink.rx" | "mavlink.tx" => {
                        filter.mavlink = true;
                    }

                    "" => {}
                    other => {
                        return Err(ApiError::BadRequest(format!(
                            "unknown record class {other:?}"
                        )));
                    }
                }
            }
        }
        if let Some(direction) = &filter.direction
            && direction != "rx"
            && direction != "tx"
        {
            return Err(ApiError::BadRequest(
                "direction must be 'rx' or 'tx'".to_owned(),
            ));
        }
        if let Some(ids) = &query.message_ids {
            filter.message_ids = Some(
                ids.split(',')
                    .filter(|value| !value.is_empty())
                    .map(|value| {
                        value.trim().parse::<u32>().map_err(|_| {
                            ApiError::BadRequest(format!("invalid MAVLink message ID {value:?}"))
                        })
                    })
                    .collect::<Result<Vec<_>, _>>()?,
            );
        }
        if let Some(names) = &query.messages {
            filter.messages = Some(
                names
                    .split(',')
                    .map(str::trim)
                    .filter(|name| !name.is_empty())
                    .map(str::to_uppercase)
                    .collect(),
            );
        }
        Ok(filter)
    }

    fn from_message_query(query: &MessageQuery) -> Result<Self, ApiError> {
        let mut filter = Self::from_query(&RecordQuery {
            after: None,
            last_ms: None,
            classes: Some("mavlink".to_owned()),
            source: None,
            event: None,
            level: None,
            direction: query.direction.clone(),
            message_ids: query.message_ids.clone(),
            messages: query.messages.clone(),
            wait_ms: 0,
            limit: None,
        })?;
        if let Some(pairs) = &query.eq {
            for pair in pairs
                .split(',')
                .map(str::trim)
                .filter(|pair| !pair.is_empty())
            {
                let Some((field, expected)) = pair.split_once('=') else {
                    return Err(ApiError::BadRequest(format!(
                        "eq expects field=value, got {pair:?}"
                    )));
                };
                let expected = serde_json::from_str(expected)
                    .unwrap_or_else(|_| Value::String(expected.to_owned()));
                filter.equal.push((field.trim().to_owned(), expected));
            }
        }
        filter.contains = query
            .contains
            .as_ref()
            .filter(|needle| !needle.is_empty())
            .map(|needle| needle.to_lowercase());
        Ok(filter)
    }

    fn matches(&self, record: &JournalRecord) -> bool {
        match &record.payload {
            RecordPayload::Diagnostic(event) => {
                self.diagnostics
                    && self
                        .source
                        .as_ref()
                        .is_none_or(|source| source == &event.source)
                    && self.event.as_ref().is_none_or(|name| name == &event.event)
                    && self.level.is_none_or(|level| level == event.level)
            }
            RecordPayload::MavlinkFrame(frame) => {
                self.mavlink
                    && self.direction.as_ref().is_none_or(|direction| {
                        direction
                            == match frame.direction {
                                crate::records::Direction::Rx => "rx",
                                crate::records::Direction::Tx => "tx",
                            }
                    })
                    && self
                        .message_ids
                        .as_ref()
                        .is_none_or(|ids| ids.contains(&frame.message_id))
                    && self
                        .messages
                        .as_ref()
                        .is_none_or(|names| names.contains(&frame.message_name))
                    && self
                        .equal
                        .iter()
                        .all(|(field, expected)| frame.fields.get(field) == Some(expected))
                    && self.contains.as_ref().is_none_or(|needle| {
                        frame.message_name.to_lowercase().contains(needle)
                            || Value::Object(frame.fields.clone())
                                .to_string()
                                .to_lowercase()
                                .contains(needle)
                    })
            }
        }
    }
}

async fn records(
    State(state): State<Arc<AppState>>,
    Query(query): Query<RecordQuery>,
) -> Result<Json<RecordBatch>, ApiError> {
    read_record_batch(state, query, None).await
}

async fn diagnostic_events(
    State(state): State<Arc<AppState>>,
    Query(query): Query<RecordQuery>,
) -> Result<Json<RecordBatch>, ApiError> {
    read_record_batch(state, query, Some("diagnostic.event")).await
}

async fn mavlink_frames(
    State(state): State<Arc<AppState>>,
    Query(query): Query<RecordQuery>,
) -> Result<Json<RecordBatch>, ApiError> {
    read_record_batch(state, query, Some("mavlink.frame")).await
}

/// Fail fast if the caller's `expected_generation` baseline no longer
/// matches LinkHub's live generation. Only enforced when the caller actually
/// passes a baseline and a MAVLink link is configured; otherwise there is
/// nothing to protect and the check is a no-op.
async fn check_generation(state: &AppState, expected: Option<&str>) -> Result<(), ApiError> {
    let (Some(expected), Some(link)) = (expected, state.link.as_ref()) else {
        return Ok(());
    };
    let current = generation_token(state.journal.run_id(), link.status().clock_epoch);
    if current != expected {
        let (tail, _) = state.journal.checkpoint().await?;
        return Err(ApiError::GenerationChanged {
            expected: expected.to_owned(),
            current,
            cursor: format_cursor(tail),
        });
    }
    Ok(())
}

async fn mavlink_messages(
    State(state): State<Arc<AppState>>,
    Query(query): Query<MessageQuery>,
) -> Result<Json<MessageBatch>, ApiError> {
    let filter = RecordFilter::from_message_query(&query)?;
    let mut cursor = parse_cursor(query.after.as_deref())?;
    let limit = query.limit.unwrap_or(DEFAULT_MESSAGE_BATCH_LIMIT);
    if limit == 0 || limit > MAX_MESSAGE_BATCH_LIMIT {
        return Err(ApiError::BadRequest(format!(
            "limit must be between 1 and {MAX_MESSAGE_BATCH_LIMIT}"
        )));
    }
    if query.is_range() {
        return read_message_range(&state, &query, &filter, cursor, limit).await;
    }
    if query.wait_ms > MAX_MESSAGE_WAIT_MS {
        return Err(ApiError::BadRequest(format!(
            "wait_ms must not exceed {MAX_MESSAGE_WAIT_MS}"
        )));
    }
    if query
        .max_lag_ms
        .is_some_and(|value| value > MAX_MESSAGE_LAG_MS)
    {
        return Err(ApiError::BadRequest(format!(
            "max_lag_ms must not exceed {MAX_MESSAGE_LAG_MS}"
        )));
    }
    let mut live = state.journal.subscribe();
    let deadline = Instant::now() + Duration::from_millis(query.wait_ms);

    loop {
        check_generation(&state, query.expected_generation.as_deref()).await?;
        let read = state
            .journal
            .read_after_bounded(cursor, MAX_JOURNAL_SCAN_RECORDS)
            .await?;
        if let (Some(max_lag_ms), Some(first)) = (query.max_lag_ms, read.records.first())
            && state.journal.now_ns().saturating_sub(first.ingest_time_ns)
                > max_lag_ms.saturating_mul(1_000_000)
        {
            let (tail, tail_clock) = state.journal.checkpoint().await?;
            return Ok(Json(MessageBatch {
                records: Vec::new(),
                next_cursor: format_cursor(tail),
                next_clock: tail_clock,
            }));
        }
        let mut next_clock = read.tail_clock;
        let mut records = Vec::new();
        for record in read.records {
            cursor = cursor.max(record.sequence);
            next_clock = record.sim_clock;
            if filter.matches(&record) {
                records.push(record);
                if records.len() == limit {
                    break;
                }
            }
        }
        if query.collapse {
            records = collapse_state_records(records);
        }
        let records: Vec<Value> = records.iter().filter_map(encode_telemetry_record).collect();
        if !records.is_empty()
            || query.wait_ms == 0
            || Instant::now() >= deadline
            || cursor < state.journal.tail()
        {
            return Ok(Json(MessageBatch {
                records,
                next_cursor: format_cursor(cursor),
                next_clock,
            }));
        }

        match tokio::time::timeout_at(deadline, live.recv()).await {
            Ok(Ok(_)) | Ok(Err(tokio::sync::broadcast::error::RecvError::Lagged(_))) => {}
            Ok(Err(tokio::sync::broadcast::error::RecvError::Closed)) | Err(_) => {
                return Ok(Json(MessageBatch {
                    records: Vec::new(),
                    next_cursor: format_cursor(cursor),
                    next_clock,
                }));
            }
        }
    }
}

/// One-shot historical scan bounded by ingest time and/or cursor. Scans until
/// `limit` matches, the range end, or the journal tail. A batch with fewer
/// than `limit` records means the range is exhausted; otherwise continue with
/// `after=next_cursor` and the same bounds.
async fn read_message_range(
    state: &AppState,
    query: &MessageQuery,
    filter: &RecordFilter,
    mut cursor: u64,
    limit: usize,
) -> Result<Json<MessageBatch>, ApiError> {
    if query.wait_ms != 0 || query.max_lag_ms.is_some() {
        return Err(ApiError::BadRequest(
            "range queries (since_ns/until_ns/last_ms/through) do not accept wait_ms or max_lag_ms"
                .to_owned(),
        ));
    }
    if query.since_ns.is_some() && query.last_ms.is_some() {
        return Err(ApiError::BadRequest(
            "since_ns and last_ms are mutually exclusive".to_owned(),
        ));
    }
    let window = TimeWindow {
        since_ns: query.since_ns.or_else(|| {
            query.last_ms.map(|ms| {
                state
                    .journal
                    .now_ns()
                    .saturating_sub(ms.saturating_mul(1_000_000))
            })
        }),
        until_ns: query.until_ns,
    };
    let through = query
        .through
        .as_deref()
        .map(|value| parse_cursor(Some(value)))
        .transpose()?;
    check_generation(state, query.expected_generation.as_deref()).await?;

    let mut records = Vec::new();
    let mut next_clock = None;
    let mut fallback_clock;
    'scan: loop {
        let read = state
            .journal
            .read_window_bounded(cursor, window, MAX_JOURNAL_SCAN_RECORDS)
            .await?;
        fallback_clock = read.tail_clock;
        if read.records.is_empty() {
            break;
        }
        for record in read.records {
            if through.is_some_and(|through| record.sequence > through)
                || window
                    .until_ns
                    .is_some_and(|until| record.ingest_time_ns > until)
            {
                break 'scan;
            }
            cursor = record.sequence;
            next_clock = Some(record.sim_clock);
            if window
                .since_ns
                .is_some_and(|since| record.ingest_time_ns < since)
            {
                continue;
            }
            if filter.matches(&record) {
                records.push(record);
                if records.len() == limit {
                    break 'scan;
                }
            }
        }
    }
    if query.collapse {
        records = collapse_state_records(records);
    }
    Ok(Json(MessageBatch {
        records: records.iter().filter_map(encode_telemetry_record).collect(),
        next_cursor: format_cursor(cursor),
        next_clock: next_clock.unwrap_or(fallback_clock),
    }))
}

async fn read_record_batch(
    state: Arc<AppState>,
    mut query: RecordQuery,
    forced_class: Option<&str>,
) -> Result<Json<RecordBatch>, ApiError> {
    if let Some(forced_class) = forced_class {
        query.classes = Some(forced_class.to_owned());
    }
    let filter = RecordFilter::from_query(&query)?;
    let mut cursor = parse_cursor(query.after.as_deref())?;
    let limit = query.limit.unwrap_or(DEFAULT_MESSAGE_BATCH_LIMIT);
    if limit == 0 || limit > MAX_MESSAGE_BATCH_LIMIT {
        return Err(ApiError::BadRequest(format!(
            "limit must be between 1 and {MAX_MESSAGE_BATCH_LIMIT}"
        )));
    }
    if query.wait_ms > MAX_MESSAGE_WAIT_MS {
        return Err(ApiError::BadRequest(format!(
            "wait_ms must not exceed {MAX_MESSAGE_WAIT_MS}"
        )));
    }
    let mut live = state.journal.subscribe();
    let deadline = Instant::now() + Duration::from_millis(query.wait_ms);

    loop {
        let tail_before_read = state.journal.tail();
        let since_ns = query.last_ms.map(|ms| {
            state
                .journal
                .now_ns()
                .saturating_sub(ms.saturating_mul(1_000_000))
        });
        let read = state
            .journal
            .read_window_bounded(
                cursor,
                TimeWindow {
                    since_ns,
                    until_ns: None,
                },
                MAX_JOURNAL_SCAN_RECORDS,
            )
            .await?;
        if since_ns.is_some() && read.records.is_empty() {
            cursor = cursor.max(tail_before_read);
        }
        let mut next_clock = read.tail_clock;
        let mut records = Vec::new();
        for record in read.records {
            cursor = cursor.max(record.sequence);
            next_clock = record.sim_clock;
            if since_ns.is_none_or(|since| record.ingest_time_ns >= since)
                && filter.matches(&record)
            {
                records.push(record.to_api_value());
                if records.len() == limit {
                    break;
                }
            }
        }
        if !records.is_empty()
            || query.wait_ms == 0
            || Instant::now() >= deadline
            || cursor < state.journal.tail()
        {
            return Ok(Json(RecordBatch {
                records,
                next_cursor: format_cursor(cursor),
                next_clock,
            }));
        }

        match tokio::time::timeout_at(deadline, live.recv()).await {
            Ok(Ok(_)) | Ok(Err(tokio::sync::broadcast::error::RecvError::Lagged(_))) => {}
            Ok(Err(tokio::sync::broadcast::error::RecvError::Closed)) | Err(_) => {
                return Ok(Json(RecordBatch {
                    records: Vec::new(),
                    next_cursor: format_cursor(cursor),
                    next_clock,
                }));
            }
        }
    }
}

fn encode_telemetry_record(record: &JournalRecord) -> Option<Value> {
    let RecordPayload::MavlinkFrame(frame) = &record.payload else {
        return None;
    };
    Some(json!({
        "received_time": record.ingest_time_ns.to_string(),
        "received_time_ns": record.ingest_time_ns,
        "event_time": record.event_time,
        "direction": frame.direction,
        "system_id": frame.system_id,
        "component_id": frame.component_id,
        "message": frame.message_name,
        "fields": frame.fields,
        "cursor": format_cursor(record.sequence),
        "sim_clock": record.sim_clock,
    }))
}

#[derive(Debug, Deserialize)]
struct DiagnosticBatch {
    events: Vec<DiagnosticEvent>,
}

#[derive(Debug, Serialize)]
struct DiagnosticBatchResult {
    accepted: usize,
    duplicates: usize,
    cursor: String,
}

async fn ingest_diagnostics(
    State(state): State<Arc<AppState>>,
    Json(batch): Json<DiagnosticBatch>,
) -> Result<(StatusCode, Json<DiagnosticBatchResult>), ApiError> {
    if batch.events.is_empty() {
        return Err(ApiError::BadRequest(
            "events must contain at least one event".to_owned(),
        ));
    }
    let mut accepted = 0;
    let mut duplicates = 0;
    let mut last_sequence = state.journal.tail();
    for event in batch.events {
        validate_diagnostic(&event)?;
        let result = state.journal.append_diagnostic(event).await?;
        last_sequence = last_sequence.max(result.sequence);
        if result.appended {
            accepted += 1;
        } else {
            duplicates += 1;
        }
    }
    Ok((
        StatusCode::ACCEPTED,
        Json(DiagnosticBatchResult {
            accepted,
            duplicates,
            cursor: format_cursor(last_sequence),
        }),
    ))
}

fn validate_diagnostic(event: &DiagnosticEvent) -> Result<(), ApiError> {
    if event.source.trim().is_empty()
        || event.source_instance.trim().is_empty()
        || event.category.trim().is_empty()
        || event.event.trim().is_empty()
    {
        return Err(ApiError::BadRequest(
            "source, source_instance, category, and event must be non-empty".to_owned(),
        ));
    }
    Ok(())
}

#[derive(Debug, Deserialize)]
struct SendFrameRequest {
    frame_base64: String,
}

#[derive(Debug, Deserialize)]
struct SendMessageRequest {
    message: String,
    fields: serde_json::Map<String, Value>,
    source_system: Option<u8>,
    source_component: Option<u8>,
}

#[derive(Debug, Deserialize)]
struct CommandRequest {
    #[serde(with = "dialect_json::command")]
    command: MavCmd,
    #[serde(default)]
    params: Vec<f64>,
    target_system: Option<u8>,
    target_component: Option<u8>,
    #[serde(default = "default_timeout_ms")]
    timeout_ms: u64,
}

async fn execute_command(
    State(state): State<Arc<AppState>>,
    Json(request): Json<CommandRequest>,
) -> Result<Json<Value>, ApiError> {
    let operations = require_operations(&state)?;
    let result = operations
        .command(
            request.command,
            &request.params,
            request.target_system,
            request.target_component,
            operation_timeout(request.timeout_ms)?,
        )
        .await?;
    Ok(Json(
        serde_json::to_value(result).expect("command result is serializable"),
    ))
}

#[derive(Debug, Default, Deserialize)]
struct OperationQuery {
    timeout_ms: Option<u64>,
    target_system: Option<u8>,
    target_component: Option<u8>,
}

async fn get_parameter(
    State(state): State<Arc<AppState>>,
    Path(name): Path<String>,
    Query(query): Query<OperationQuery>,
) -> Result<Json<Value>, ApiError> {
    let result = require_operations(&state)?
        .get_parameter(
            &name,
            operation_timeout(query.timeout_ms.unwrap_or(default_timeout_ms()))?,
        )
        .await?;
    Ok(Json(
        serde_json::to_value(result).expect("parameter result is serializable"),
    ))
}

#[derive(Debug, Deserialize)]
struct SetParameterRequest {
    #[serde(flatten)]
    value: ParameterValue,
    timeout_ms: Option<u64>,
}

async fn set_parameter(
    State(state): State<Arc<AppState>>,
    Path(name): Path<String>,
    Json(request): Json<SetParameterRequest>,
) -> Result<Json<Value>, ApiError> {
    let result = require_operations(&state)?
        .set_parameter(
            &name,
            request.value,
            operation_timeout(request.timeout_ms.unwrap_or(default_timeout_ms()))?,
        )
        .await?;
    Ok(Json(
        serde_json::to_value(result).expect("parameter result is serializable"),
    ))
}

async fn list_parameters(
    State(state): State<Arc<AppState>>,
    Query(query): Query<OperationQuery>,
) -> Result<Json<Value>, ApiError> {
    let parameters = require_operations(&state)?
        .list_parameters(operation_timeout(query.timeout_ms.unwrap_or(15_000))?)
        .await?;
    Ok(Json(json!({"parameters": parameters})))
}

#[derive(Debug, Deserialize)]
struct GetParametersRequest {
    names: Vec<String>,
    #[serde(default = "default_batch_timeout_ms")]
    timeout_ms: u64,
    #[serde(default = "default_parameter_retries")]
    retries: usize,
}

async fn get_parameters(
    State(state): State<Arc<AppState>>,
    Json(request): Json<GetParametersRequest>,
) -> Result<Json<Value>, ApiError> {
    let parameters = require_operations(&state)?
        .get_parameters(
            &request.names,
            operation_timeout(request.timeout_ms)?,
            request.retries,
        )
        .await?;
    Ok(Json(json!({"parameters": parameters})))
}

#[derive(Debug, Deserialize)]
struct SetParametersRequest {
    parameters: Vec<ParameterSetting>,
    #[serde(default = "default_batch_timeout_ms")]
    timeout_ms: u64,
    #[serde(default = "default_parameter_retries")]
    retries: usize,
}

async fn set_parameters(
    State(state): State<Arc<AppState>>,
    Json(request): Json<SetParametersRequest>,
) -> Result<Json<Value>, ApiError> {
    let parameters = require_operations(&state)?
        .set_parameters(
            &request.parameters,
            operation_timeout(request.timeout_ms)?,
            request.retries,
        )
        .await?;
    Ok(Json(json!({"parameters": parameters})))
}

#[derive(Debug, Deserialize)]
struct RequestMessageRequest {
    message: Value,
    target_system: Option<u8>,
    target_component: Option<u8>,
    #[serde(default = "default_timeout_ms")]
    timeout_ms: u64,
}

async fn request_message(
    State(state): State<Arc<AppState>>,
    Json(request): Json<RequestMessageRequest>,
) -> Result<Json<Value>, ApiError> {
    let message = request
        .message
        .as_str()
        .ok_or_else(|| ApiError::BadRequest("message must be a message name".to_owned()))?;
    let result = require_operations(&state)?
        .request_message(
            message,
            request.target_system,
            request.target_component,
            operation_timeout(request.timeout_ms)?,
        )
        .await?;
    Ok(Json(result))
}

async fn autopilot_version(
    State(state): State<Arc<AppState>>,
    Query(query): Query<OperationQuery>,
) -> Result<Json<Value>, ApiError> {
    let result = require_operations(&state)?
        .autopilot_version(
            query.target_system,
            query.target_component,
            operation_timeout(query.timeout_ms.unwrap_or(default_timeout_ms()))?,
        )
        .await?;
    Ok(Json(result))
}

async fn capabilities(
    State(state): State<Arc<AppState>>,
    Query(query): Query<OperationQuery>,
) -> Result<Json<Value>, ApiError> {
    let result = require_operations(&state)?
        .capabilities(operation_timeout(
            query.timeout_ms.unwrap_or(default_timeout_ms()),
        )?)
        .await?;
    Ok(Json(result))
}

async fn components(State(state): State<Arc<AppState>>) -> Json<Value> {
    Json(json!({
        "components": state
            .link
            .as_ref()
            .map_or_else(Vec::new, MavlinkLinkHandle::components),
    }))
}

async fn get_message_interval(
    State(state): State<Arc<AppState>>,
    Path(message): Path<String>,
    Query(query): Query<OperationQuery>,
) -> Result<Json<Value>, ApiError> {
    let result = require_operations(&state)?
        .message_interval(
            &message,
            operation_timeout(query.timeout_ms.unwrap_or(default_timeout_ms()))?,
        )
        .await?;
    Ok(Json(result))
}

#[derive(Debug, Deserialize)]
struct FileQuery {
    path: Option<String>,
}

async fn files(
    State(state): State<Arc<AppState>>,
    Query(query): Query<FileQuery>,
) -> Result<Response, ApiError> {
    let path = required_path(query.path)?;
    let files = require_operations(&state)?
        .list_files(&path, Duration::from_secs(30))
        .await?;
    Ok(Json(json!({"files": files})).into_response())
}

async fn upload_file(
    State(state): State<Arc<AppState>>,
    Query(query): Query<FileQuery>,
    body: Bytes,
) -> Result<(StatusCode, Json<TransferInfo>), ApiError> {
    let path = required_path(query.path)?;
    let info = require_operations(&state)?.start_file_upload(
        &path,
        body.to_vec(),
        Duration::from_secs(15),
    );
    Ok((StatusCode::ACCEPTED, Json(info)))
}

async fn remove_file(
    State(state): State<Arc<AppState>>,
    Query(query): Query<FileQuery>,
) -> Result<Json<Value>, ApiError> {
    let path = required_path(query.path)?;
    require_operations(&state)?
        .remove_file(&path, Duration::from_secs(30))
        .await?;
    Ok(Json(json!({"removed": path})))
}

#[derive(Debug, Deserialize)]
struct DirectoryRequest {
    path: String,
}

async fn create_directory(
    State(state): State<Arc<AppState>>,
    Json(request): Json<DirectoryRequest>,
) -> Result<Json<Value>, ApiError> {
    if request.path.is_empty() {
        return Err(ApiError::BadRequest("path is required".to_owned()));
    }
    let created = require_operations(&state)?
        .create_directory(&request.path, Duration::from_secs(30))
        .await?;
    Ok(Json(json!({"path": request.path, "created": created})))
}

#[derive(Debug, Deserialize)]
struct LogQuery {
    #[serde(default = "default_log_timeout_ms")]
    timeout_ms: u64,
}

async fn list_logs(
    State(state): State<Arc<AppState>>,
    Query(query): Query<LogQuery>,
) -> Result<Json<Value>, ApiError> {
    let logs = require_operations(&state)?
        .list_logs(operation_timeout(query.timeout_ms)?)
        .await?;
    Ok(Json(json!({"logs": logs})))
}

/// A transfer to run in the background. Poll it at `/v1/mavlink/transfers/{id}`
/// and collect the verified content from `.../content` once it is complete.
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum StartTransfer {
    FtpDownload {
        path: String,
        #[serde(default = "default_true")]
        verify_crc: bool,
        /// Fail after this long without gaining a contiguous byte.
        #[serde(default = "default_stall_timeout_ms")]
        stall_timeout_ms: u64,
    },
    LogDownload {
        log_id: u16,
        /// Silence after which a request is repeated.
        #[serde(default = "default_transfer_packet_timeout_ms")]
        packet_timeout_ms: u64,
        #[serde(default = "default_transfer_retries")]
        max_retries: u32,
    },
}

async fn start_transfer(
    State(state): State<Arc<AppState>>,
    Json(request): Json<StartTransfer>,
) -> Result<(StatusCode, Json<TransferInfo>), ApiError> {
    let operations = require_operations(&state)?;
    let info = match request {
        StartTransfer::FtpDownload {
            path,
            verify_crc,
            stall_timeout_ms,
        } => {
            if path.is_empty() {
                return Err(ApiError::BadRequest("path is required".to_owned()));
            }
            operations.start_file_download(&path, verify_crc, operation_timeout(stall_timeout_ms)?)
        }
        StartTransfer::LogDownload {
            log_id,
            packet_timeout_ms,
            max_retries,
        } => operations.start_log_download(
            log_id,
            operation_timeout(packet_timeout_ms)?,
            max_retries,
        ),
    };
    Ok((StatusCode::ACCEPTED, Json(info)))
}

async fn list_transfers(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    let transfers = require_operations(&state)?.transfers().list();
    Ok(Json(json!({"transfers": transfers})))
}

async fn get_transfer(
    State(state): State<Arc<AppState>>,
    Path(id): Path<u64>,
) -> Result<Json<TransferInfo>, ApiError> {
    require_operations(&state)?
        .transfers()
        .get(id)
        .map(Json)
        .ok_or_else(|| ApiError::NotFound(format!("transfer {id}")))
}

async fn transfer_content(
    State(state): State<Arc<AppState>>,
    Path(id): Path<u64>,
) -> Result<Response, ApiError> {
    let content = require_operations(&state)?
        .transfers()
        .content(id)
        .map_err(|error| match error {
            ContentError::NotFound => ApiError::NotFound(format!("transfer {id}")),
            ContentError::NotReady => ApiError::Conflict(format!("transfer {id} is not complete")),
            ContentError::Gone => {
                ApiError::Gone(format!("transfer {id}'s content is no longer held"))
            }
        })?;
    Response::builder()
        .status(StatusCode::OK)
        .header(CONTENT_TYPE, "application/octet-stream")
        .header("X-Transfer-Id", id.to_string())
        .body(Body::from(Bytes::copy_from_slice(&content)))
        .map_err(|error| ApiError::BadRequest(error.to_string()))
}

/// Stops a queued or running transfer, or forgets a finished one.
async fn cancel_transfer(
    State(state): State<Arc<AppState>>,
    Path(id): Path<u64>,
) -> Result<(StatusCode, Json<Value>), ApiError> {
    match require_operations(&state)?.transfers().cancel(id) {
        CancelResult::NotFound => Err(ApiError::NotFound(format!("transfer {id}"))),
        CancelResult::Requested => Ok((
            StatusCode::ACCEPTED,
            Json(json!({"id": id, "cancelling": true})),
        )),
        CancelResult::Removed => Ok((StatusCode::OK, Json(json!({"id": id, "removed": true})))),
    }
}

async fn motor_status(State(state): State<Arc<AppState>>) -> Json<Value> {
    Json(state.motor.as_ref().map_or_else(
        || json!({"available": false}),
        |motor| serde_json::to_value(motor.status()).expect("motor status is serializable"),
    ))
}

#[derive(Debug, Deserialize)]
struct SetMotorRequest {
    experiment_id: Uuid,
    device_id: String,
    control_id: String,
    speed_percent: u8,
    direction: MotorDirection,
    timeout_ms: u64,
}

async fn set_motor(
    State(state): State<Arc<AppState>>,
    Json(request): Json<SetMotorRequest>,
) -> Result<Json<Value>, ApiError> {
    let _operation = state.motor_experiment_operation.lock().await;
    let active = require_experiments(&state)?
        .active()
        .ok_or(ExperimentError::NotRunning)?;
    if active.id != request.experiment_id {
        return Err(ExperimentError::Changed.into());
    }
    if active.stopping {
        return Err(ExperimentError::Stopping.into());
    }
    let motor = require_motor(&state)?;
    motor
        .set_running(
            request.device_id,
            request.control_id,
            request.speed_percent,
            request.direction,
            request.timeout_ms,
        )
        .await?;
    Ok(Json(
        serde_json::to_value(motor.status()).expect("motor status is serializable"),
    ))
}

async fn stop_motor(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    let motor = require_motor(&state)?;
    motor.stop().await?;
    Ok(Json(
        serde_json::to_value(motor.status()).expect("motor status is serializable"),
    ))
}

async fn experiment_status(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    Ok(Json(
        json!({ "active": require_experiments(&state)?.active() }),
    ))
}

async fn latest_finalization(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    let store = require_experiments(&state)?;
    let exclude = store
        .active()
        .filter(|active| !active.stopping)
        .map(|active| active.id);
    let finalization = store
        .artifacts
        .status
        .latest(exclude)
        .await
        .map_err(ApiError::Conflict)?;
    Ok(Json(json!({ "finalization": finalization })))
}

async fn experiment_finalization(
    State(state): State<Arc<AppState>>,
    Path(id): Path<Uuid>,
) -> Result<Json<Value>, ApiError> {
    let finalization = require_experiments(&state)?
        .artifacts
        .status
        .get(id)
        .await
        .map_err(ApiError::Conflict)?;
    Ok(Json(json!({ "finalization": finalization })))
}

async fn retry_finalization(
    State(state): State<Arc<AppState>>,
    Path(id): Path<Uuid>,
) -> Result<Json<Value>, ApiError> {
    tokio::spawn(async move {
        let _operation = state.motor_experiment_operation.lock().await;
        if require_experiments(&state)?
            .active()
            .is_some_and(|active| active.id == id && active.stopping)
        {
            stop_experiment_motor(&state, id).await?;
        }
        let finalization = require_experiments(&state)?.retry_artifacts(id).await?;
        Ok(Json(json!({ "finalization": finalization })))
    })
    .await
    .map_err(|error| ApiError::Conflict(format!("Artifact retry task failed: {error}")))?
}

async fn acknowledge_finalization(
    State(state): State<Arc<AppState>>,
    Path(id): Path<Uuid>,
) -> Result<Json<Value>, ApiError> {
    tokio::spawn(async move {
        let finalization = require_experiments(&state)?
            .artifacts
            .status
            .acknowledge(id)
            .await
            .map_err(ApiError::Conflict)?;
        Ok(Json(json!({ "finalization": finalization })))
    })
    .await
    .map_err(|error| ApiError::Conflict(format!("Artifact acknowledgment task failed: {error}")))?
}

async fn cancel_finalization(
    State(state): State<Arc<AppState>>,
    Path(id): Path<Uuid>,
) -> Result<Json<Value>, ApiError> {
    tokio::spawn(async move {
        let finalization = require_experiments(&state)?
            .artifacts
            .status
            .cancel(id)
            .await
            .map_err(ApiError::Conflict)?;
        Ok(Json(json!({ "finalization": finalization })))
    })
    .await
    .map_err(|error| ApiError::Conflict(format!("Artifact cancellation task failed: {error}")))?
}

fn escape_html(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}

fn file_url(id: Uuid, path: &std::path::Path) -> String {
    let mut url = format!("/v1/experiment/{id}/files/");
    for (index, component) in path.components().enumerate() {
        if index > 0 {
            url.push('/');
        }
        for byte in component.as_os_str().to_string_lossy().bytes() {
            if byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'_' | b'.') {
                url.push(char::from(byte));
            } else {
                use std::fmt::Write;
                write!(url, "%{byte:02X}").expect("write string");
            }
        }
    }
    url
}

async fn experiment_files(
    State(state): State<Arc<AppState>>,
    Path(id): Path<Uuid>,
) -> Result<Html<String>, ApiError> {
    let job = require_experiments(&state)?
        .artifacts
        .status
        .get(id)
        .await
        .map_err(ApiError::NotFound)?;
    let mut pending = vec![job.directory.clone()];
    let mut files = Vec::new();
    while let Some(directory) = pending.pop() {
        let mut entries = tokio::fs::read_dir(&directory)
            .await
            .map_err(|error| ApiError::Conflict(format!("Read saved directory: {error}")))?;
        while let Some(entry) = entries
            .next_entry()
            .await
            .map_err(|error| ApiError::Conflict(format!("Read saved directory: {error}")))?
        {
            let kind = entry
                .file_type()
                .await
                .map_err(|error| ApiError::Conflict(error.to_string()))?;
            if kind.is_symlink() {
                continue;
            }
            if kind.is_dir() {
                pending.push(entry.path());
            } else if kind.is_file() {
                files.push(
                    entry
                        .path()
                        .strip_prefix(&job.directory)
                        .expect("contained entry")
                        .to_owned(),
                );
            }
        }
    }
    files.sort();
    let mut html = format!(
        "<!doctype html><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width\"><title>Saved experiment data</title><h1>{}</h1><p>{}</p><ul>",
        escape_html(&job.name),
        escape_html(&job.directory.display().to_string()),
    );
    for file in files {
        html.push_str(&format!(
            "<li><a href=\"{}\">{}</a></li>",
            file_url(id, &file),
            escape_html(&file.display().to_string())
        ));
    }
    html.push_str("</ul>");
    Ok(Html(html))
}

async fn experiment_file(
    State(state): State<Arc<AppState>>,
    Path((id, file)): Path<(Uuid, String)>,
) -> Result<Response, ApiError> {
    if file.contains(['\\', ':'])
        || std::path::Path::new(&file)
            .components()
            .any(|component| !matches!(component, std::path::Component::Normal(_)))
    {
        return Err(ApiError::BadRequest("Invalid artifact path".into()));
    }
    let job = require_experiments(&state)?
        .artifacts
        .status
        .get(id)
        .await
        .map_err(ApiError::NotFound)?;
    let root = tokio::fs::canonicalize(&job.directory)
        .await
        .map_err(|error| ApiError::NotFound(error.to_string()))?;
    let path = tokio::fs::canonicalize(root.join(&file))
        .await
        .map_err(|error| ApiError::NotFound(error.to_string()))?;
    if !path.starts_with(&root) {
        return Err(ApiError::BadRequest(
            "Artifact is outside its experiment directory".into(),
        ));
    }
    let file = tokio::fs::File::open(path)
        .await
        .map_err(|error| ApiError::NotFound(error.to_string()))?;
    let metadata = file
        .metadata()
        .await
        .map_err(|error| ApiError::Conflict(error.to_string()))?;
    if !metadata.is_file() {
        return Err(ApiError::BadRequest("Artifact must be a file".into()));
    }
    let stream = futures_util::stream::try_unfold(file, |mut file| async move {
        let mut buffer = vec![0_u8; 64 * 1024];
        let count = file.read(&mut buffer).await?;
        if count == 0 {
            Ok::<_, std::io::Error>(None)
        } else {
            buffer.truncate(count);
            Ok(Some((buffer, file)))
        }
    });
    Response::builder()
        .header(CONTENT_TYPE, "application/octet-stream")
        .header("Content-Length", metadata.len())
        .header("X-Content-Type-Options", "nosniff")
        .body(Body::from_stream(stream))
        .map_err(|error| ApiError::Conflict(error.to_string()))
}

#[derive(Debug, Deserialize)]
struct StartExperimentRequest {
    name: String,
    #[serde(default)]
    description: String,
    #[serde(default)]
    telemetry_profile: Option<String>,
}

async fn start_experiment(
    State(state): State<Arc<AppState>>,
    Json(request): Json<StartExperimentRequest>,
) -> Result<Json<Value>, ApiError> {
    tokio::spawn(async move {
        let _operation = state.motor_experiment_operation.lock().await;
        let active = require_experiments(&state)?
            .start(
                &request.name,
                &request.description,
                request.telemetry_profile.as_deref(),
            )
            .await?;
        Ok(Json(json!({ "active": active })))
    })
    .await
    .map_err(|error| ApiError::Conflict(format!("Experiment startup task failed: {error}")))?
}

#[derive(Debug, Deserialize)]
struct MarkExperimentRequest {
    label: String,
}

async fn mark_experiment(
    State(state): State<Arc<AppState>>,
    Json(request): Json<MarkExperimentRequest>,
) -> Result<Json<Value>, ApiError> {
    Ok(Json(
        require_experiments(&state)?.mark(&request.label).await?,
    ))
}

#[derive(Debug, Deserialize)]
struct StopExperimentRequest {
    experiment_id: Uuid,
}

async fn stop_experiment_motor(state: &AppState, id: Uuid) -> Result<(), ApiError> {
    require_experiments(state)?.begin_stopping(id)?;
    if let Some(motor) = &state.motor {
        let status = motor.status();
        if status.connected {
            motor.stop().await?;
        } else if status.running || status.stopping || status.speed_percent > 0 {
            return Err(ApiError::Conflict(
                "Motor state is unconfirmed; experiment remains stopping".to_owned(),
            ));
        }
    }
    Ok(())
}

async fn prepare_experiment_stop(
    State(state): State<Arc<AppState>>,
    Json(request): Json<StopExperimentRequest>,
) -> Result<Json<Value>, ApiError> {
    // Dropping an HTTP request must not cancel an accepted shutdown.
    tokio::spawn(async move {
        let _operation = state.motor_experiment_operation.lock().await;
        stop_experiment_motor(&state, request.experiment_id).await?;
        Ok(Json(
            json!({ "active": require_experiments(&state)?.active() }),
        ))
    })
    .await
    .map_err(|error| ApiError::Conflict(format!("Experiment shutdown task failed: {error}")))?
}

async fn stop_experiment(
    State(state): State<Arc<AppState>>,
    Json(request): Json<StopExperimentRequest>,
) -> Result<Json<Value>, ApiError> {
    tokio::spawn(async move {
        let _operation = state.motor_experiment_operation.lock().await;
        if require_experiments(&state)?
            .active()
            .is_some_and(|active| active.id != request.experiment_id)
        {
            return Err(ExperimentError::Changed.into());
        }
        if let Some(saved) = require_experiments(&state)?.saved(request.experiment_id) {
            return Ok(Json(
                serde_json::to_value(saved).expect("saved experiment is serializable"),
            ));
        }
        stop_experiment_motor(&state, request.experiment_id).await?;
        let saved = require_experiments(&state)?.stop().await?;
        Ok(Json(
            serde_json::to_value(saved).expect("saved experiment is serializable"),
        ))
    })
    .await
    .map_err(|error| ApiError::Conflict(format!("Experiment shutdown task failed: {error}")))?
}

fn require_experiments(state: &AppState) -> Result<&ExperimentStore, ApiError> {
    state
        .experiments
        .as_deref()
        .ok_or_else(|| ApiError::NotFound("Experiment logging is not configured".to_owned()))
}

/// Browser URL and a QR payload that also advertises native HTTP capture.
struct CameraUrls {
    browser: Option<String>,
    qr: String,
}

fn camera_urls(camera: CameraConfig) -> Result<CameraUrls, String> {
    let native = format!(
        "{}/camera",
        crate::tls::lan_url(camera.address, camera.http_port, "http")?
    );
    let browser = camera
        .https_port
        .map(|port| {
            crate::tls::lan_url(camera.address, port, "https").map(|url| format!("{url}/camera"))
        })
        .transpose()?;
    let qr = match &browser {
        Some(browser) => {
            let mut url = reqwest::Url::parse(browser)
                .map_err(|error| format!("Cannot encode camera QR URL: {error}"))?;
            url.query_pairs_mut().append_pair("native_http", &native);
            url.into()
        }
        None => native,
    };
    Ok(CameraUrls { browser, qr })
}

/// Camera connection details and recordings received for the running experiment.
async fn camera_status(State(state): State<Arc<AppState>>) -> Result<Json<Value>, ApiError> {
    let store = require_experiments(&state)?;
    let (url, qr_url, reason) = match state.camera.map(camera_urls) {
        Some(Ok(urls)) => {
            let reason = urls.browser.is_none().then(|| {
                "HTTPS is off: scan this QR inside the native camera app. Browser capture requires --https-port."
                    .to_owned()
            });
            (urls.browser, Some(urls.qr), reason)
        }
        Some(Err(reason)) => (None, None, Some(reason)),
        None => (
            None,
            None,
            Some("LAN camera access is not configured.".to_owned()),
        ),
    };
    let qr_svg = qr_url
        .as_deref()
        .map(|url| {
            let code = QrCode::new(url.as_bytes()).map_err(|error| {
                ApiError::Conflict(format!("Camera QR generation failed: {error}"))
            })?;
            Ok::<_, ApiError>(
                code.render::<qrcode::render::svg::Color>()
                    .min_dimensions(240, 240)
                    .build(),
            )
        })
        .transpose()?;
    let active = store.active();
    let videos = match &active {
        Some(active) => store.cameras.videos(active.id).await,
        None => Vec::new(),
    };
    Ok(Json(json!({
        "url": url,
        "reason": reason,
        "qr_svg": qr_svg,
        "phones": store.cameras.connected(),
        "experiment_id": active.map(|active| active.id),
        "videos": videos,
        "now_ns": state.journal.now_ns(),
        "gopro": store.recorder.check_status(store.active()).await,
    })))
}

#[derive(Debug, Default, Deserialize)]
struct CameraHeartbeat {
    #[serde(default)]
    label: String,
    #[serde(default)]
    recording: Option<Uuid>,
    capture: Option<CameraCapture>,
}

async fn camera_heartbeat(
    State(state): State<Arc<AppState>>,
    Path(stream): Path<String>,
    Json(heartbeat): Json<CameraHeartbeat>,
) -> Result<Json<Value>, ApiError> {
    let store = require_experiments(&state)?;
    store.cameras.heartbeat(
        &stream,
        &heartbeat.label,
        heartbeat.recording,
        heartbeat.capture,
    )?;
    Ok(Json(json!({ "active": store.active() })))
}

async fn camera_preview(
    State(state): State<Arc<AppState>>,
    Path(stream): Path<String>,
) -> Result<impl IntoResponse, ApiError> {
    let phone = require_experiments(&state)?
        .cameras
        .phone(&stream)
        .ok_or_else(|| ApiError::NotFound("Camera is not connected".to_owned()))?;
    let image = phone.capture.and_then(|capture| capture.preview);
    Ok((
        [(CACHE_CONTROL, "no-store")],
        Json(json!({ "image": image })),
    ))
}

async fn camera_disconnect(
    State(state): State<Arc<AppState>>,
    Path(stream): Path<String>,
) -> Result<Json<Value>, ApiError> {
    let removed = require_experiments(&state)?.cameras.disconnect(&stream);
    Ok(Json(json!({ "removed": removed })))
}

#[derive(Debug, Deserialize)]
struct VideoChunkQuery {
    seq: u64,
    #[serde(default, rename = "final")]
    last: bool,
}

async fn upload_video_chunk(
    State(state): State<Arc<AppState>>,
    Path((id, stream)): Path<(Uuid, String)>,
    Query(query): Query<VideoChunkQuery>,
    headers: HeaderMap,
    body: Bytes,
) -> Result<Json<Value>, ApiError> {
    let content_type = headers
        .get(CONTENT_TYPE)
        .and_then(|value| value.to_str().ok())
        .unwrap_or_default();
    let video = require_experiments(&state)?
        .cameras
        .append_video(id, &stream, query.seq, query.last, content_type, &body)
        .await?;
    Ok(Json(
        serde_json::to_value(video).expect("video stream is serializable"),
    ))
}

async fn camera_page() -> Html<&'static str> {
    Html(include_str!("camera.html"))
}

async fn set_message_rates(
    State(state): State<Arc<AppState>>,
    Json(rates): Json<serde_json::Map<String, Value>>,
) -> Result<Json<Value>, ApiError> {
    if rates.is_empty() {
        return Err(ApiError::BadRequest(
            "at least one message rate is required".to_owned(),
        ));
    }
    let configured = require_operations(&state)?
        .set_message_rates(&rates, std::time::Duration::from_secs(10))
        .await?;
    Ok(Json(json!({"configured": configured})))
}

async fn send_mavlink_message(
    State(state): State<Arc<AppState>>,
    Json(request): Json<SendMessageRequest>,
) -> Result<(StatusCode, Json<Value>), ApiError> {
    let link = state
        .link
        .as_ref()
        .ok_or_else(|| ApiError::BadRequest("MAVLink is not configured".to_owned()))?;
    let sequence = link
        .send_message_fields(
            &request.message.to_uppercase(),
            &request.fields,
            request.source_system,
            request.source_component,
        )
        .await
        .map_err(|error| match error {
            LinkError::Codec(_) | LinkError::InvalidFrame(_) => {
                ApiError::BadRequest(error.to_string())
            }
            other => ApiError::Link(other),
        })?;
    Ok((
        StatusCode::ACCEPTED,
        Json(json!({
            "accepted": true,
            "after_cursor": format_cursor(sequence),
        })),
    ))
}

fn require_operations(state: &AppState) -> Result<&MavlinkOperations, ApiError> {
    state
        .operations
        .as_ref()
        .ok_or_else(|| ApiError::BadRequest("MAVLink is not configured".to_owned()))
}

fn require_motor(state: &AppState) -> Result<&MotorHandle, ApiError> {
    state
        .motor
        .as_ref()
        .ok_or_else(|| ApiError::NotFound("Bluetooth motor support is not configured".to_owned()))
}

const fn default_timeout_ms() -> u64 {
    3_000
}

const fn default_batch_timeout_ms() -> u64 {
    15_000
}

const fn default_parameter_retries() -> usize {
    2
}

const fn default_log_timeout_ms() -> u64 {
    1_000
}

/// Transfers run over lossy links, so they wait longer than a one-shot query.
const fn default_transfer_packet_timeout_ms() -> u64 {
    2_000
}

const fn default_transfer_retries() -> u32 {
    10
}

const fn default_stall_timeout_ms() -> u64 {
    15_000
}

const fn default_true() -> bool {
    true
}

fn required_path(path: Option<String>) -> Result<String, ApiError> {
    path.filter(|path| !path.is_empty())
        .ok_or_else(|| ApiError::BadRequest("path is required".to_owned()))
}

fn operation_timeout(milliseconds: u64) -> Result<std::time::Duration, ApiError> {
    if milliseconds == 0 || milliseconds > 120_000 {
        return Err(ApiError::BadRequest(
            "timeout_ms must be between 1 and 120000".to_owned(),
        ));
    }
    Ok(std::time::Duration::from_millis(milliseconds))
}

async fn send_mavlink_frame(
    State(state): State<Arc<AppState>>,
    Json(request): Json<SendFrameRequest>,
) -> Result<(StatusCode, Json<Value>), ApiError> {
    let link = state
        .link
        .as_ref()
        .ok_or_else(|| ApiError::BadRequest("MAVLink is not configured".to_owned()))?;
    let frame = BASE64
        .decode(request.frame_base64)
        .map_err(|error| ApiError::BadRequest(format!("invalid frame_base64: {error}")))?;
    let frame_size = frame.len();
    let sequence = link.send_raw(frame).await?;
    Ok((
        StatusCode::ACCEPTED,
        Json(json!({
            "accepted": true,
            "frame_size": frame_size,
            "after_cursor": format_cursor(sequence),
        })),
    ))
}

fn parse_cursor(value: Option<&str>) -> Result<u64, ApiError> {
    let Some(value) = value else {
        return Ok(0);
    };
    let sequence = value.strip_prefix("v1:").unwrap_or(value);
    sequence
        .parse()
        .map_err(|_| ApiError::BadRequest("cursor must be 'v1:<sequence>'".to_owned()))
}

#[cfg(test)]
mod tests {
    use axum::{
        body::{Body, to_bytes},
        http::Request,
    };
    use mavlink_protocol::{
        codec::{
            FrameReader, MavHeader, MavMessage,
            dialect::{MavParamType, PARAM_VALUE_DATA},
            serialize_message,
        },
        types::CharArray,
    };
    use serde_json::Map;
    use tempfile::TempDir;
    use tower::ServiceExt;
    use uuid::Uuid;

    use tokio::{
        io::{AsyncReadExt, AsyncWriteExt},
        net::TcpListener,
        time::timeout,
    };

    use super::*;
    use crate::{
        journal::JournalConfig,
        mavlink::{MavlinkLinkConfig, autopilot_heartbeat_message, start_link},
        records::{DiagnosticLevel, Direction, MavlinkFrame, RecordPayload, wall_time_ns},
    };

    async fn json_response(app: &Router, request: Request<Body>) -> (StatusCode, Value) {
        let response = app.clone().oneshot(request).await.expect("response");
        let status = response.status();
        let body = to_bytes(response.into_body(), usize::MAX)
            .await
            .expect("body");
        (status, serde_json::from_slice(&body).unwrap_or(Value::Null))
    }

    fn csv_app(journal: JournalHandle) -> Router {
        let mapping = CsvMapping::from_json(include_str!("../csv-map.json")).expect("CSV mapping");
        router_with_motor_and_static(journal, None, None, None, None, false, Some(mapping))
    }

    #[tokio::test]
    async fn repeated_stop_joins_saved_job_and_directory_links_download_only_run_artifacts() {
        let temp = TempDir::new().unwrap();
        let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
            temp.path().join("journal"),
            Uuid::new_v4(),
        ))
        .await
        .unwrap();
        let app = router_with_motor_and_static(
            journal,
            None,
            None,
            Some(ExperimentConfig {
                directory: temp.path().join("experiments"),
                camera: None,
                gopro: None,
                time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
            }),
            None,
            false,
            None,
        );
        let (code, started) = json_response(
            &app,
            Request::post("/v1/experiment/start")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"name":"<Run>"}"#))
                .unwrap(),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        let id = started["active"]["id"].as_str().unwrap();
        let (code, pending) = json_response(
            &app,
            Request::get("/v1/experiment/finalization")
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        assert!(pending["finalization"].is_null());
        let stop_request = || {
            Request::post("/v1/experiment/stop")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(json!({"experiment_id": id}).to_string()))
                .unwrap()
        };
        let (code, saved) = json_response(&app, stop_request()).await;
        assert_eq!(code, StatusCode::OK);
        let (code, finishing) = json_response(
            &app,
            Request::get("/v1/experiment/finalization")
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        assert_eq!(finishing["finalization"]["experiment_id"], id);
        let original = tokio::fs::read(saved["path"].as_str().unwrap())
            .await
            .unwrap();
        let (code, repeated) = json_response(&app, stop_request()).await;
        assert_eq!(code, StatusCode::OK);
        assert_eq!(repeated, saved);
        assert_eq!(
            tokio::fs::read(saved["path"].as_str().unwrap())
                .await
                .unwrap(),
            original
        );

        let index = app
            .clone()
            .oneshot(
                Request::get(format!("/v1/experiment/{id}/files"))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(index.status(), StatusCode::OK);
        let html = String::from_utf8(
            to_bytes(index.into_body(), usize::MAX)
                .await
                .unwrap()
                .to_vec(),
        )
        .unwrap();
        assert!(html.contains("&lt;Run&gt;"));
        assert!(html.contains(&format!("/v1/experiment/{id}/files/mavlog.json")));
        let file = app
            .clone()
            .oneshot(
                Request::get(format!("/v1/experiment/{id}/files/mavlog.json"))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(file.status(), StatusCode::OK);
        assert_eq!(
            to_bytes(file.into_body(), usize::MAX)
                .await
                .unwrap()
                .as_ref(),
            original.as_slice()
        );
        let (code, _) = json_response(
            &app,
            Request::get(format!("/v1/experiment/{id}/files/%2e%2e%5csecret.yaml",))
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(code, StatusCode::BAD_REQUEST);
        journal_task.abort();
    }

    fn csv_post(filename: &str, body: impl Into<Body>) -> Request<Body> {
        Request::post(format!("/v1/csv?filename={filename}"))
            .header(CONTENT_TYPE, "text/csv; charset=utf-8")
            .body(body.into())
            .expect("CSV request")
    }

    #[tokio::test]
    async fn csv_is_mapped_deduplicated_readable_and_persisted() {
        let temp = TempDir::new().expect("temp directory");
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .expect("journal");
        let app = csv_app(journal.clone());
        let (_, initial) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(initial["available"], true);
        assert_eq!(initial["latest"], Value::Null);
        assert_eq!(initial["recent"], json!([]));
        assert_eq!(initial["rows_received"], 0);

        let (status, header) = json_response(
            &app,
            csv_post("test.csv", "_rownum,_time,_time_unix_us,input,raw,gain\r\n"),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(header["accepted"], 0);
        assert_eq!(journal.tail(), 0);

        let rows = "1,12:34:56.001,1735734896001000,A1,-8388608,64\r\n2,12:34:56.101,1735734896101000,B2,8388607,32\n";
        let (status, accepted) = json_response(&app, csv_post("test.csv", rows)).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(accepted["accepted"], 2);
        assert_eq!(accepted["cursor"], "v1:2");
        let (_, duplicate) = json_response(&app, csv_post("test.csv", rows)).await;
        assert_eq!(duplicate["accepted"], 0);
        assert_eq!(duplicate["duplicates"], 2);

        let (_, latest) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(latest["latest"]["filename"], "test.csv");
        assert_eq!(latest["latest"]["source_sequence"], 2);
        assert_eq!(latest["latest"]["sequence"], 2);
        assert!(latest["latest"]["received_time_ns"].as_u64().unwrap() > 0);
        assert_eq!(latest["latest"]["values"]["rownum"], 2);
        assert_eq!(latest["latest"]["values"]["device_time"], "12:34:56.101");
        assert_eq!(latest["latest"]["values"]["input"], "B2");
        assert_eq!(latest["latest"]["values"]["raw"], 8388607.0);
        assert_eq!(latest["latest"]["values"]["gain"], 32);
        assert_eq!(latest["recent"].as_array().unwrap().len(), 2);
        assert_eq!(latest["rows_received"], 2);
        let first = &latest["recent"][0];
        let last = &latest["recent"][1];
        let received = last["received_time_ns"].as_u64().unwrap();
        assert_eq!(first["received_time_ns"], last["received_time_ns"]);
        assert_eq!(last["sample_time_ns"], received);
        assert_eq!(
            first["sample_time_ns"].as_u64().unwrap(),
            received - 100_000_000
        );
        assert_eq!(last["time_quality"], "estimated");
        assert_eq!(last["clock_epoch"], 1);

        let (_, next_file) = json_response(
            &app,
            csv_post("next.csv", "1,12:35:00.001,1735734900001000,A1,25,64\n"),
        )
        .await;
        assert_eq!(next_file["accepted"], 1);
        let (_, latest) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(latest["rows_received"], 3);
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
        let saved = crate::journal::read_persisted(temp.path(), 0, None)
            .await
            .expect("saved readings");
        assert_eq!(saved.len(), 3);
        let RecordPayload::Diagnostic(event) = &saved[0].payload else {
            panic!("expected CSV diagnostic");
        };
        assert_eq!(event.source, "esp32.strain");
        assert_eq!(event.event, "csv.sample");
        assert_eq!(event.source_sequence, 1);
        assert_eq!(event.fields["filename"], "test.csv");
        assert_eq!(event.fields["values"]["input"], "A1");
        assert_eq!(event.fields["values"]["raw"], -8388608.0);
        assert_eq!(event.fields["sample_time_ns"], received - 100_000_000);
        assert_eq!(event.fields["time_quality"], "estimated");
    }

    #[tokio::test]
    async fn csv_batch_anchors_final_row_when_device_counter_restarts() {
        let temp = TempDir::new().expect("temp directory");
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .expect("journal");
        let app = csv_app(journal.clone());
        let (status, _) = json_response(
            &app,
            csv_post("transition.csv",
                "19000,12:00:00.100,1735732800100000,A1,1,64\n1,12:00:00.200,1735732800200000,B1,2,64\n2,12:00:00.300,1735732800300000,A2,3,32\n"),
        ).await;
        assert_eq!(status, StatusCode::OK);
        let (_, state) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(state["rows_received"], 3);
        let received = state["latest"]["received_time_ns"].as_u64().unwrap();
        assert_eq!(state["latest"]["sample_time_ns"], received);
        assert_eq!(state["latest"]["clock_epoch"], 2);
        assert_eq!(state["recent"][0]["sample_time_ns"], received - 200_000_000);
        assert_eq!(state["recent"][1]["sample_time_ns"], received - 100_000_000);
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn csv_count_exceeds_recent_cache_and_excludes_invalid_rows() {
        let temp = TempDir::new().expect("temp directory");
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .expect("journal");
        let app = csv_app(journal.clone());
        let rows = (1..=8)
            .map(|n| format!("{n},12:00:00,1735732800000000,A1,1,64\n"))
            .collect::<String>();
        let (status, _) = json_response(&app, csv_post("test.csv", rows.clone())).await;
        assert_eq!(status, StatusCode::OK);
        let (_, duplicates) = json_response(&app, csv_post("test.csv", rows)).await;
        assert_eq!(duplicates["duplicates"], 8);
        let (status, _) = json_response(
            &app,
            csv_post("test.csv", "9,12:00:00,1735732800000000,A1,NaN,64\n"),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        let (_, state) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(state["rows_received"], 8);
        assert_eq!(state["recent"].as_array().unwrap().len(), 5);
        assert_eq!(state["latest"]["values"]["rownum"], 8);

        let restarted = csv_app(journal.clone());
        let (_, state) = json_response(
            &restarted,
            Request::get("/v1/csv").body(Body::empty()).unwrap(),
        )
        .await;
        assert_eq!(state["rows_received"], 0);
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn csv_rejects_invalid_batches_without_partial_ingestion() {
        let temp = TempDir::new().expect("temp directory");
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .expect("journal");
        let app = csv_app(journal.clone());
        for body in [
            "",
            "1,12:00:00,0,A1,1,64\n2,12:00:01,0,A1,NaN,64\n",
            "1,12:00:00,0,A1,1\n",
            "-1,12:00:00,0,A1,1,64\n",
            "1,12:00:00,0,A1,1,64\n2,25:00:00,0,A1,1,64\n",
        ] {
            let (status, error) = json_response(&app, csv_post("test.csv", body)).await;
            assert_eq!(status, StatusCode::BAD_REQUEST, "{body}");
            assert_eq!(error["error"], "invalid_csv");
            assert_eq!(journal.tail(), 0);
        }
        for request in [
            csv_post("..%2Ftest.csv", "1,12:00:00,0,A1,1,64"),
            csv_post("test.csv", vec![0xff]),
            Request::post("/v1/csv?filename=test.csv")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from("{}"))
                .unwrap(),
            Request::post("/v1/csv")
                .header(CONTENT_TYPE, "text/csv")
                .body(Body::from("1,12:00:00,0,A1,1,64"))
                .unwrap(),
        ] {
            let (status, _) = json_response(&app, request).await;
            assert_eq!(status, StatusCode::BAD_REQUEST);
            assert_eq!(journal.tail(), 0);
        }
        let response = app
            .oneshot(csv_post("test.csv", vec![b'1'; MAX_CSV_BYTES + 1]))
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::PAYLOAD_TOO_LARGE);
        assert_eq!(journal.tail(), 0);
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn csv_requires_a_runtime_mapping() {
        let temp = TempDir::new().expect("temp directory");
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .expect("journal");
        let app = router(journal.clone(), None);
        let (_, status) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(
            status,
            json!({
                "available": false, "columns": [], "rows_received": 0, "latest": null, "recent": [],
            })
        );
        let (status, error) =
            json_response(&app, csv_post("test.csv", "1,12:00:00,0,A1,1,64")).await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"], "not_ready");
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn csv_accepts_a_different_runtime_schema_and_quoted_text() {
        let temp = TempDir::new().expect("temp directory");
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .unwrap();
        let mapping = CsvMapping::from_json(
            r#"{
                "source": "bench.temperature",
                "sequence_column": "sample",
                "columns": [
                    {"column": "temperature", "field": "temperature_c", "type": "number"},
                    {"column": "sample", "field": "index", "type": "u64"},
                    {"column": "label", "field": "sensor", "type": "string"}
                ]
            }"#,
        )
        .unwrap();
        let app = router_with_motor_and_static(
            journal.clone(),
            None,
            None,
            None,
            None,
            false,
            Some(mapping),
        );
        let rows: String = (42..49)
            .map(|sequence| format!("-12.5,{sequence},\"bench, \"\"left\"\"\"\r\n"))
            .collect();
        let (status, result) = json_response(
            &app,
            csv_post(
                "temperature.csv",
                format!("temperature,sample,label\r\n{rows}"),
            ),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(result["accepted"], 7);
        let (_, status) =
            json_response(&app, Request::get("/v1/csv").body(Body::empty()).unwrap()).await;
        assert_eq!(status["latest"]["source"], "bench.temperature");
        assert_eq!(
            status["latest"]["values"],
            json!({"temperature_c": -12.5, "index": 48, "sensor": "bench, \"left\""})
        );
        assert_eq!(
            status["columns"],
            json!(["temperature_c", "index", "sensor"])
        );
        assert_eq!(status["recent"].as_array().unwrap().len(), 5);
        assert_eq!(status["recent"][0]["source_sequence"], 44);
        assert_eq!(status["recent"][4]["source_sequence"], 48);
        let records = journal.read_after(0).await.unwrap().records;
        let RecordPayload::Diagnostic(event) = &records[0].payload else {
            panic!("expected CSV diagnostic");
        };
        assert_eq!(event.source, "bench.temperature");
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }

    #[tokio::test]
    async fn experiment_start_survives_a_disconnected_http_client() {
        #[derive(Debug)]
        struct DelayedClock {
            entered: tokio::sync::Notify,
            release: tokio::sync::Notify,
        }
        #[async_trait::async_trait]
        impl crate::clock::TimeSynchronizer for DelayedClock {
            async fn synchronize(&self) -> Result<crate::clock::TimeSample, String> {
                self.entered.notify_one();
                self.release.notified().await;
                crate::clock::tests::TestSynchronizer(Ok(0))
                    .synchronize()
                    .await
            }
        }
        let temp = TempDir::new().unwrap();
        let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
            temp.path().join("journal"),
            Uuid::new_v4(),
        ))
        .await
        .unwrap();
        let clock = Arc::new(DelayedClock {
            entered: tokio::sync::Notify::new(),
            release: tokio::sync::Notify::new(),
        });
        let app = router_with_motor_and_static(
            journal.clone(),
            None,
            None,
            Some(ExperimentConfig {
                directory: temp.path().join("experiments"),
                gopro: None,
                time_synchronizer: clock.clone(),
                camera: None,
            }),
            None,
            false,
            None,
        );
        let request = Request::post("/v1/experiment/start")
            .header(CONTENT_TYPE, "application/json")
            .body(Body::from(r#"{"name":"Disconnected start"}"#))
            .unwrap();
        let client = tokio::spawn(app.clone().oneshot(request));
        tokio::time::timeout(std::time::Duration::from_secs(3), clock.entered.notified())
            .await
            .unwrap();
        client.abort();
        assert!(client.await.unwrap_err().is_cancelled());
        clock.release.notify_one();
        let active = tokio::time::timeout(std::time::Duration::from_secs(3), async {
            loop {
                let (_, status) = json_response(
                    &app,
                    Request::get("/v1/experiment").body(Body::empty()).unwrap(),
                )
                .await;
                if !status["active"].is_null() {
                    break status["active"].clone();
                }
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            }
        })
        .await
        .unwrap();
        assert_eq!(active["name"], "Disconnected start");
        assert!(
            std::path::Path::new(active["directory"].as_str().unwrap())
                .join("finalization.json")
                .exists()
        );
        journal.shutdown().await.unwrap();
        journal_task.await.unwrap();
    }

    #[tokio::test]
    async fn camera_urls_use_local_hostname_for_wildcard_listeners() {
        let temp = TempDir::new().expect("temp directory");
        let config = JournalConfig::for_directory(temp.path().join("journal"), Uuid::new_v4());
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let computer_name = hostname::get().unwrap().into_string().unwrap();
        let short_name = computer_name
            .split('.')
            .next()
            .unwrap()
            .to_ascii_lowercase();
        let named_url = format!("https://{short_name}.local:9443/camera");
        for (listen, expected) in [
            ("0.0.0.0", named_url.as_str()),
            ("::", named_url.as_str()),
            ("192.168.1.20", "https://192.168.1.20:9443/camera"),
            ("2001:db8::1", "https://[2001:db8::1]:9443/camera"),
        ] {
            let app = router_with_motor_and_static(
                journal.clone(),
                None,
                None,
                Some(ExperimentConfig {
                    directory: temp.path().join("experiments"),
                    gopro: None,
                    time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
                    camera: Some(CameraConfig {
                        address: listen.parse().unwrap(),
                        http_port: 9080,
                        https_port: Some(9443),
                    }),
                }),
                None,
                false,
                None,
            );
            let (status, camera) = json_response(
                &app,
                Request::get("/v1/camera").body(Body::empty()).unwrap(),
            )
            .await;
            assert_eq!(status, StatusCode::OK);
            assert_eq!(camera["url"], expected, "{listen}");
            assert_eq!(camera["reason"], Value::Null);
            assert!(camera["qr_svg"].as_str().unwrap().contains("<svg"));
        }
        task.abort();
    }

    #[test]
    fn camera_urls_embed_native_http_without_changing_browser_address() {
        for address in ["192.168.1.20", "fd00::20"] {
            let urls = camera_urls(CameraConfig {
                address: address.parse().unwrap(),
                http_port: 9080,
                https_port: Some(9443),
            })
            .unwrap();
            let browser = reqwest::Url::parse(urls.browser.as_ref().unwrap()).unwrap();
            assert_eq!(browser.scheme(), "https");
            assert_eq!(browser.port(), Some(9443));
            assert_eq!(browser.query(), None);
            let qr = reqwest::Url::parse(&urls.qr).unwrap();
            assert_eq!(qr.path(), "/camera");
            let pairs: Vec<_> = qr.query_pairs().collect();
            assert_eq!(pairs.len(), 1);
            assert_eq!(pairs[0].0, "native_http");
            let native = reqwest::Url::parse(&pairs[0].1).unwrap();
            assert_eq!(native.scheme(), "http");
            assert_eq!(native.host(), browser.host());
            assert_eq!(native.port(), Some(9080));
            assert_eq!(native.path(), "/camera");
        }
    }

    #[tokio::test]
    async fn camera_urls_support_native_http_without_https() {
        let temp = TempDir::new().expect("temp directory");
        let config = JournalConfig::for_directory(temp.path().join("journal"), Uuid::new_v4());
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let camera_config = CameraConfig {
            address: "192.168.1.20".parse().unwrap(),
            http_port: 9080,
            https_port: None,
        };
        assert_eq!(
            camera_urls(camera_config).unwrap().qr,
            "http://192.168.1.20:9080/camera"
        );
        assert!(
            camera_urls(CameraConfig {
                address: "127.0.0.1".parse().unwrap(),
                ..camera_config
            })
            .is_err()
        );
        let app = router_with_motor_and_static(
            journal.clone(),
            None,
            None,
            Some(ExperimentConfig {
                directory: temp.path().join("experiments"),
                time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
                camera: Some(camera_config),
                gopro: None,
            }),
            None,
            false,
            None,
        );
        let (status, camera) = json_response(
            &app,
            Request::get("/v1/camera").body(Body::empty()).unwrap(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(camera["url"], Value::Null);
        assert!(camera["qr_svg"].as_str().unwrap().contains("<svg"));
        assert!(
            camera["reason"]
                .as_str()
                .unwrap()
                .contains("native camera app")
        );
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }

    #[tokio::test]
    async fn camera_phones_register_independently_and_upload_video_chunks() {
        let temp = TempDir::new().expect("temp directory");
        let config = JournalConfig::for_directory(temp.path().join("journal"), Uuid::new_v4());
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let app = router_with_motor_and_static(
            journal.clone(),
            None,
            None,
            Some(ExperimentConfig {
                directory: temp.path().join("experiments"),
                gopro: None,
                time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
                camera: Some(CameraConfig {
                    address: "192.168.1.20".parse().unwrap(),
                    http_port: 9080,
                    https_port: Some(9443),
                }),
            }),
            None,
            false,
            None,
        );
        let camera_status = || {
            json_response(
                &app,
                Request::get("/v1/camera").body(Body::empty()).unwrap(),
            )
        };
        let heartbeat = |recording: &str| {
            Request::post("/v1/camera/phone1/heartbeat")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(format!(
                    r#"{{"label":"Tripod","recording":{recording},"capture":{{"width":1280,"height":720,"frame_rate":60,"mime_type":"video/mp4;codecs=avc1.42E01E","video_bits_per_second":12000000,"preview":"data:image/jpeg;base64,/9j/2Q=="}}}}"#
                )))
                .unwrap()
        };
        let (status, camera) = camera_status().await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(camera["url"], "https://192.168.1.20:9443/camera");
        assert!(camera["qr_svg"].as_str().expect("svg").contains("<svg"));
        assert_eq!(camera["phones"], json!([]));

        let (status, idle) = json_response(&app, heartbeat("null")).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(idle["active"], Value::Null);
        let (_, camera) = camera_status().await;
        assert_eq!(camera["phones"][0]["label"], "Tripod");
        assert_eq!(
            camera["phones"][0]["capture"],
            json!({"width": 1280, "height": 720, "frame_rate": 60.0,
                "mime_type": "video/mp4;codecs=avc1.42E01E", "video_bits_per_second": 12000000})
        );
        let (status, preview) = json_response(
            &app,
            Request::get("/v1/camera/phone1/preview")
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(preview["image"], "data:image/jpeg;base64,/9j/2Q==");
        for image in [
            "data:image/svg+xml;base64,PHN2Zz4=".to_owned(),
            "data:image/jpeg;base64,invalid!".to_owned(),
            format!("data:image/jpeg;base64,{}", "A".repeat(128 * 1024)),
        ] {
            let (status, _) = json_response(
                &app,
                Request::post("/v1/camera/phone1/heartbeat")
                    .header(CONTENT_TYPE, "application/json")
                    .body(Body::from(
                        json!({"capture": {"preview": image}}).to_string(),
                    ))
                    .unwrap(),
            )
            .await;
            assert_eq!(status, StatusCode::BAD_REQUEST);
        }
        let (_, disconnected) = json_response(
            &app,
            Request::delete("/v1/camera/phone1")
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(disconnected["removed"], true);
        let (_, camera) = camera_status().await;
        assert_eq!(camera["phones"], json!([]));
        let (status, _) = json_response(
            &app,
            Request::get("/v1/camera/phone1/preview")
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        json_response(&app, heartbeat("null")).await;

        let (_, started) = json_response(
            &app,
            Request::post("/v1/experiment/start")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"name":"cam"}"#))
                .unwrap(),
        )
        .await;
        let id = started["active"]["id"].as_str().expect("id").to_owned();
        let (_, polled) = json_response(&app, heartbeat("null")).await;
        assert_eq!(polled["active"]["id"], id);
        json_response(&app, heartbeat(&format!("\"{id}\""))).await;
        let (_, camera) = camera_status().await;
        assert_eq!(camera["experiment_id"], id);
        assert_eq!(camera["phones"][0]["recording"], id);

        let (status, video) = json_response(
            &app,
            Request::post(format!("/v1/experiment/{id}/video/phone1?seq=0"))
                .header(CONTENT_TYPE, "video/webm;codecs=vp8")
                .body(Body::from("frames"))
                .unwrap(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(video["file"], "video-phone1.webm");
        assert_eq!(video["finished"], false);
        let (status, saved) = json_response(
            &app,
            Request::post(format!("/v1/experiment/{id}/video/phone1?seq=1&final=true"))
                .header(CONTENT_TYPE, "video/webm;codecs=vp8")
                .body(Body::empty())
                .unwrap(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(saved["bytes"], 6);
        assert_eq!(saved["chunks"], 2);
        assert_eq!(saved["finished"], false);
        let (status, rejected) = json_response(
            &app,
            Request::post(format!("/v1/experiment/{id}/video/phone2?seq=3"))
                .header(CONTENT_TYPE, "video/mp4")
                .body(Body::from("x"))
                .unwrap(),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(rejected["error"], "video_out_of_order");

        let page = app
            .clone()
            .oneshot(Request::get("/camera").body(Body::empty()).unwrap())
            .await
            .expect("page");
        assert_eq!(page.status(), StatusCode::OK);

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[test]
    fn command_and_parameter_requests_preserve_dialect_json() {
        let command: CommandRequest = serde_json::from_value(json!({
            "command": {"type": "MAV_CMD_COMPONENT_ARM_DISARM"},
            "params": [1.0]
        }))
        .expect("command request");
        assert_eq!(command.command, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM);
        assert!(serde_json::from_value::<CommandRequest>(json!({"command": 400})).is_err());

        let parameter: SetParameterRequest = serde_json::from_value(json!({
            "value": 1.0,
            "type": {"type": "MAV_PARAM_TYPE_REAL32"}
        }))
        .expect("parameter request");
        assert_eq!(parameter.value, ParameterValue::Real32(1.0));
        assert!(
            serde_json::from_value::<SetParameterRequest>(json!({"value": 1.0, "type": 9}))
                .is_err()
        );

        let batch: SetParametersRequest = serde_json::from_value(json!({
            "parameters": [{"name": "RAWES_MODE", "value": 0.0}]
        }))
        .expect("default parameter type");
        assert_eq!(batch.parameters[0].value, ParameterValue::Real32(0.0));
    }

    #[test]
    fn parameter_requests_validate_integer_types_and_ranges() {
        let parameter: SetParameterRequest = serde_json::from_value(json!({
            "value": -42,
            "type": {"type": "MAV_PARAM_TYPE_INT16"},
            "timeout_ms": 500
        }))
        .unwrap();
        assert_eq!(parameter.value, ParameterValue::Int16(-42));
        assert_eq!(parameter.timeout_ms, Some(500));
        for (param_type, value) in [
            ("INT8", 128.0),
            ("INT16", -32769.0),
            ("INT32", 3.5),
            ("UINT8", 1.0),
            ("REAL64", 1.0),
        ] {
            let setting = json!({
                "value": value,
                "type": {"type": format!("MAV_PARAM_TYPE_{param_type}")}
            });
            assert!(serde_json::from_value::<SetParameterRequest>(setting.clone()).is_err());
            let mut named = setting;
            named["name"] = json!("TEST");
            assert!(
                serde_json::from_value::<SetParametersRequest>(json!({"parameters": [named]}))
                    .is_err()
            );
        }
    }

    fn heartbeat_frame(sequence: u8, system_id: u8, component_id: u8) -> Vec<u8> {
        serialize_message(
            &autopilot_heartbeat_message(),
            MavHeader {
                sequence,
                system_id,
                component_id,
            },
        )
    }

    #[tokio::test]
    async fn parameter_http_operations_roundtrip_typed_values_over_mavlink() {
        let values = [
            ("INT8", -12.0, MavParamType::MAV_PARAM_TYPE_INT8),
            ("INT16", 30000.0, MavParamType::MAV_PARAM_TYPE_INT16),
            ("INT32", 16_777_218.0, MavParamType::MAV_PARAM_TYPE_INT32),
            ("REAL32", 1.25, MavParamType::MAV_PARAM_TYPE_REAL32),
        ];
        let server = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = server.local_addr().unwrap();
        let peer = tokio::spawn(async move {
            let (socket, _) = server.accept().await.unwrap();
            let (read, mut write) = socket.into_split();
            write.write_all(&heartbeat_frame(0, 1, 1)).await.unwrap();
            let mut reader = FrameReader::new(Box::new(read));
            let mut sequence = 1_u8;
            while let Ok(frame) = reader.recv().await {
                let replies = match frame.message {
                    MavMessage::PARAM_REQUEST_LIST(_) => values.to_vec(),
                    MavMessage::PARAM_REQUEST_READ(request) => values
                        .iter()
                        .copied()
                        .filter(|(name, _, _)| request.param_id.to_str() == Ok(*name))
                        .collect(),
                    MavMessage::PARAM_SET(request) => vec![(
                        values
                            .iter()
                            .find(|(name, _, _)| request.param_id.to_str() == Ok(*name))
                            .unwrap()
                            .0,
                        request.param_value,
                        request.param_type,
                    )],
                    _ => continue,
                };
                for (name, value, param_type) in replies {
                    let index = values
                        .iter()
                        .position(|(candidate, _, _)| *candidate == name)
                        .unwrap();
                    let response = MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                        param_id: CharArray::from(name),
                        param_value: value,
                        param_type,
                        param_index: index as u16,
                        param_count: values.len() as u16,
                    });
                    write
                        .write_all(&serialize_message(
                            &response,
                            MavHeader {
                                sequence,
                                system_id: 1,
                                component_id: 1,
                            },
                        ))
                        .await
                        .unwrap();
                    sequence = sequence.wrapping_add(1);
                }
            }
        });
        let temp = TempDir::new().unwrap();
        let (journal, task) =
            JournalHandle::start(JournalConfig::for_directory(temp.path(), Uuid::new_v4()))
                .await
                .unwrap();
        let (link, link_task) = start_link(MavlinkLinkConfig::sitl(address), journal.clone());
        timeout(Duration::from_secs(2), async {
            let mut status = link.subscribe_status();
            while !status.borrow().ready {
                status.changed().await.unwrap();
            }
        })
        .await
        .unwrap();
        let app = router(journal.clone(), Some(link));

        async fn call(app: &Router, method: &str, path: &str, body: Value) -> Value {
            let request = Request::builder()
                .method(method)
                .uri(path)
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(serde_json::to_vec(&body).unwrap()))
                .unwrap();
            let response = app.clone().oneshot(request).await.unwrap();
            let status = response.status();
            let bytes = to_bytes(response.into_body(), usize::MAX).await.unwrap();
            let result: Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(status, StatusCode::OK, "{result}");
            result
        }
        let mut settings = Vec::new();
        for (name, value, param_type) in values {
            let path = format!("/v1/mavlink/parameters/{name}");
            let read = call(&app, "GET", &path, Value::Null).await;
            assert_eq!(read["value"].as_f64(), Some(f64::from(value)));
            assert_eq!(read["value"].is_i64(), name != "REAL32");
            let setting = json!({
                "name": name, "value": value,
                "type": dialect_json::parameter_type::to_value(&param_type).unwrap()
            });
            let written = call(&app, "PUT", &path, setting.clone()).await;
            assert_eq!(written["value"], read["value"]);
            assert_eq!(written["type"], read["type"]);
            settings.push(setting);
        }
        let listed = call(&app, "GET", "/v1/mavlink/parameters", Value::Null).await;
        let selected = call(
            &app,
            "POST",
            "/v1/mavlink/parameters",
            json!({"names": ["REAL32", "INT8"], "timeout_ms": 3000, "retries": 2}),
        )
        .await;
        let selected = selected["parameters"].as_array().unwrap();
        assert_eq!(selected.len(), 2);
        assert_eq!(selected[0]["name"], "REAL32");
        assert_eq!(selected[0]["value"], 1.25);
        assert_eq!(selected[1]["name"], "INT8");
        assert_eq!(selected[1]["value"], -12);
        for names in [json!(["INT8", "int8"]), json!(["INVALID-NAME"])] {
            let response = app
                .clone()
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/v1/mavlink/parameters")
                        .header(CONTENT_TYPE, "application/json")
                        .body(Body::from(json!({"names": names}).to_string()))
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(response.status(), StatusCode::BAD_REQUEST);
        }
        let written = call(
            &app,
            "PUT",
            "/v1/mavlink/parameters",
            json!({"parameters": settings}),
        )
        .await;
        assert_eq!(listed["parameters"].as_array().unwrap().len(), values.len());
        for record in written["parameters"].as_array().unwrap() {
            let name = record["name"].as_str().unwrap();
            let expected = listed["parameters"]
                .as_array()
                .unwrap()
                .iter()
                .find(|item| item["name"] == name)
                .unwrap();
            assert_eq!(record["value"], expected["value"]);
            assert_eq!(record["type"], expected["type"]);
            assert!(record["after_cursor"].as_str().unwrap().starts_with("v1:"));
        }
        link_task.abort();
        peer.abort();
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }

    fn event(run_id: Uuid) -> DiagnosticEvent {
        DiagnosticEvent {
            schema_version: 1,
            run_id,
            source: "groundstation".to_owned(),
            source_instance: "gcs-1".to_owned(),
            source_sequence: 1,
            source_wall_time_ns: wall_time_ns(),
            source_monotonic_ns: Some(10),
            sim_time_ns: Some(20),
            sim_time_quality: None,
            level: DiagnosticLevel::Info,
            category: "operation".to_owned(),
            event: "operation.requested".to_owned(),
            message: "requested".to_owned(),
            correlation_id: Some(Uuid::new_v4()),
            causation_id: None,
            fields: Map::new(),
            related_records: Vec::new(),
        }
    }

    fn mavlink_frame(
        message_id: u32,
        message_name: &str,
        fields: Map<String, Value>,
    ) -> MavlinkFrame {
        MavlinkFrame {
            link_id: "test".to_owned(),
            direction: Direction::Rx,
            protocol_version: 2,
            sequence: 1,
            system_id: 1,
            component_id: 1,
            message_id,
            message_name: message_name.to_owned(),
            fields,
            signed: false,
            frame: Vec::new(),
        }
    }

    #[tokio::test]
    async fn ingests_deduplicates_and_batches_diagnostics() {
        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path(), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let app = router(journal.clone(), None);
        let body = serde_json::to_vec(&json!({"events": [event(run_id)]})).expect("request JSON");

        let first = app
            .clone()
            .oneshot(
                Request::post("/v1/diagnostics/events")
                    .header(CONTENT_TYPE, "application/json")
                    .body(Body::from(body.clone()))
                    .expect("request"),
            )
            .await
            .expect("response");
        let duplicate = app
            .clone()
            .oneshot(
                Request::post("/v1/diagnostics/events")
                    .header(CONTENT_TYPE, "application/json")
                    .body(Body::from(body))
                    .expect("request"),
            )
            .await
            .expect("response");
        let read = app
            .clone()
            .oneshot(
                Request::get("/v1/diagnostics/events?last_ms=300000")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");

        assert_eq!(first.status(), StatusCode::ACCEPTED);
        let duplicate_body = to_bytes(duplicate.into_body(), usize::MAX)
            .await
            .expect("duplicate body");
        assert_eq!(
            serde_json::from_slice::<Value>(&duplicate_body).expect("duplicate JSON")["duplicates"],
            1
        );
        let batch_body = to_bytes(read.into_body(), usize::MAX)
            .await
            .expect("batch body");
        let batch: Value = serde_json::from_slice(&batch_body).expect("diagnostic batch");
        assert_eq!(batch["records"][0]["kind"], "diagnostic.event");
        assert_eq!(batch["records"][0]["data"]["source"], "groundstation");
        assert_eq!(batch["next_cursor"], "v1:1");

        journal.flush().await.expect("flush");
        tokio::time::sleep(Duration::from_millis(2)).await;
        let expired = app
            .oneshot(
                Request::get("/v1/diagnostics/events?last_ms=0")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");
        assert_eq!(expired.status(), StatusCode::OK);
        let bytes = to_bytes(expired.into_body(), usize::MAX)
            .await
            .expect("expired batch body");
        let batch: Value = serde_json::from_slice(&bytes).expect("expired batch JSON");
        assert_eq!(batch["records"], json!([]));
        assert_eq!(batch["next_cursor"], "v1:1");

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn serves_static_files_without_shadowing_api_routes() {
        let temp = TempDir::new().expect("temp directory");
        let static_dir = temp.path().join("static");
        std::fs::create_dir(&static_dir).expect("static directory");
        std::fs::write(static_dir.join("index.html"), "linkhub ui").expect("index");
        std::fs::write(static_dir.join("app.js"), "console.log('ui')").expect("script");

        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path().join("journal"), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let app = router_with_motor_and_static(
            journal.clone(),
            None,
            None,
            None,
            Some(static_dir.clone()),
            true,
            None,
        );

        let index = app
            .clone()
            .oneshot(Request::get("/").body(Body::empty()).expect("request"))
            .await
            .expect("response");
        let script = app
            .clone()
            .oneshot(
                Request::get("/app.js")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");
        let api = app
            .oneshot(
                Request::get("/health/live")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");

        assert_eq!(index.status(), StatusCode::OK);
        assert_eq!(index.headers()[CACHE_CONTROL], "no-store");
        assert_eq!(api.headers()[CACHE_CONTROL], "no-store");
        assert_eq!(script.headers()[CACHE_CONTROL], "no-store");
        assert_eq!(
            to_bytes(index.into_body(), usize::MAX)
                .await
                .expect("index body"),
            "linkhub ui"
        );
        assert_eq!(script.status(), StatusCode::OK);
        assert_eq!(script.headers()[CONTENT_TYPE], "text/javascript");
        assert_eq!(api.status(), StatusCode::OK);

        let cached = router_with_motor_and_static(
            journal.clone(),
            None,
            None,
            None,
            Some(static_dir),
            false,
            None,
        )
        .oneshot(Request::get("/").body(Body::empty()).expect("request"))
        .await
        .expect("response");
        assert!(cached.headers().get(CACHE_CONTROL).is_none());

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn message_batch_advances_past_nonmatching_records() {
        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path(), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        journal
            .append(RecordPayload::Diagnostic(Box::new(event(run_id))), None)
            .await
            .expect("diagnostic");
        let app = router(journal.clone(), None);

        let empty = app
            .clone()
            .oneshot(
                Request::get("/v1/mavlink/messages?after=v1:0&messages=STATUSTEXT")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");
        let empty_body = to_bytes(empty.into_body(), usize::MAX)
            .await
            .expect("empty body");
        let empty_batch: Value = serde_json::from_slice(&empty_body).expect("empty message batch");
        assert_eq!(empty_batch["records"], json!([]));
        assert_eq!(empty_batch["next_cursor"], "v1:1");

        journal
            .append(
                RecordPayload::MavlinkFrame(MavlinkFrame {
                    link_id: "test".to_owned(),
                    direction: Direction::Rx,
                    protocol_version: 2,
                    sequence: 1,
                    system_id: 1,
                    component_id: 1,
                    message_id: 253,
                    message_name: "STATUSTEXT".to_owned(),
                    fields: serde_json::Map::from_iter([
                        ("severity".to_owned(), json!(6)),
                        ("text".to_owned(), json!("ready")),
                    ]),
                    signed: false,
                    frame: Vec::new(),
                }),
                None,
            )
            .await
            .expect("STATUSTEXT");

        let matched = app
            .oneshot(
                Request::get("/v1/mavlink/messages?after=v1:1&messages=STATUSTEXT&limit=1")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");
        let matched_body = to_bytes(matched.into_body(), usize::MAX)
            .await
            .expect("matched body");
        let matched_batch: Value =
            serde_json::from_slice(&matched_body).expect("matched message batch");
        assert_eq!(matched_batch["records"][0]["message"], "STATUSTEXT");
        assert_eq!(matched_batch["records"][0]["fields"]["text"], "ready");
        assert_eq!(matched_batch["next_cursor"], "v1:2");

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn message_range_query_filters_by_time_cursor_fields_and_text() {
        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let mut config = JournalConfig::for_directory(temp.path(), run_id);
        config.max_chunk_records = 2;
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let frame = |name: &str, fields: Value| {
            RecordPayload::MavlinkFrame(MavlinkFrame {
                link_id: "test".to_owned(),
                direction: Direction::Rx,
                protocol_version: 2,
                sequence: 1,
                system_id: 1,
                component_id: 1,
                message_id: 0,
                message_name: name.to_owned(),
                fields: fields.as_object().expect("fields").clone(),
                signed: false,
                frame: Vec::new(),
            })
        };
        journal
            .append(
                frame("STATUSTEXT", json!({"severity": 6, "text": "early"})),
                None,
            )
            .await
            .expect("early");
        tokio::time::sleep(Duration::from_millis(5)).await;
        let since_ns = wall_time_ns();
        for (name, fields) in [
            (
                "STATUSTEXT",
                json!({"severity": 0, "text": "Crash: Disarming"}),
            ),
            (
                "NAMED_VALUE_FLOAT",
                json!({"name": "RAWES_PEN", "value": 1.0}),
            ),
            ("NAMED_VALUE_FLOAT", json!({"name": "YFF_U", "value": 0.2})),
            ("STATUSTEXT", json!({"severity": 6, "text": "late"})),
        ] {
            journal
                .append(frame(name, fields), None)
                .await
                .expect("append");
        }
        let app = router(journal.clone(), None);
        let get = |uri: String| {
            let app = app.clone();
            async move {
                let response = app
                    .oneshot(Request::get(uri).body(Body::empty()).expect("request"))
                    .await
                    .expect("response");
                let status = response.status();
                let body = to_bytes(response.into_body(), usize::MAX)
                    .await
                    .expect("body");
                (
                    status,
                    serde_json::from_slice::<Value>(&body).expect("json"),
                )
            }
        };
        let texts = |batch: &Value| -> Vec<String> {
            batch["records"]
                .as_array()
                .expect("records")
                .iter()
                .map(|record| {
                    record["fields"]["text"]
                        .as_str()
                        .or(record["fields"]["name"].as_str())
                        .expect("text or name")
                        .to_owned()
                })
                .collect()
        };

        let (status, batch) = get(format!("/v1/mavlink/messages?since_ns={since_ns}")).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(
            texts(&batch),
            ["Crash: Disarming", "RAWES_PEN", "YFF_U", "late"]
        );

        let (_, batch) = get("/v1/mavlink/messages?through=v1:3".to_owned()).await;
        assert_eq!(texts(&batch), ["early", "Crash: Disarming", "RAWES_PEN"]);
        assert_eq!(batch["next_cursor"], "v1:3");

        let (_, batch) =
            get("/v1/mavlink/messages?last_ms=60000&eq=name=RAWES_PEN".to_owned()).await;
        assert_eq!(texts(&batch), ["RAWES_PEN"]);

        let (_, batch) =
            get("/v1/mavlink/messages?last_ms=60000&eq=severity=0&contains=crash".to_owned()).await;
        assert_eq!(texts(&batch), ["Crash: Disarming"]);

        let (_, batch) = get("/v1/mavlink/messages?last_ms=60000&limit=2".to_owned()).await;
        assert_eq!(texts(&batch), ["early", "Crash: Disarming"]);
        let (_, batch) = get(format!(
            "/v1/mavlink/messages?last_ms=60000&limit=2&after={}",
            batch["next_cursor"].as_str().expect("cursor")
        ))
        .await;
        assert_eq!(texts(&batch), ["RAWES_PEN", "YFF_U"]);

        let (status, _) = get("/v1/mavlink/messages?last_ms=1000&wait_ms=10".to_owned()).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        let (status, _) = get(format!(
            "/v1/mavlink/messages?last_ms=1000&since_ns={since_ns}"
        ))
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn message_batch_skips_stale_backlog_to_the_current_tail() {
        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path(), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        journal
            .append(RecordPayload::Diagnostic(Box::new(event(run_id))), None)
            .await
            .expect("diagnostic");
        let app = router(journal.clone(), None);

        let response = app
            .oneshot(
                Request::get("/v1/mavlink/messages?after=v1:0&max_lag_ms=0")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");
        let body = to_bytes(response.into_body(), usize::MAX)
            .await
            .expect("response body");
        let batch: Value = serde_json::from_slice(&body).expect("message batch");

        assert_eq!(batch["records"], json!([]));
        assert_eq!(batch["next_cursor"], "v1:1");

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn message_batch_rejects_stale_expected_generation() {
        let server = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("test listener");
        let address = server.local_addr().expect("listener address");
        let peer = tokio::spawn(async move {
            let (mut socket, _) = server.accept().await.expect("accept link");
            socket
                .write_all(&heartbeat_frame(1, 1, 1))
                .await
                .expect("send vehicle heartbeat");
            // Keep the socket open for the rest of the test so the link
            // stays connected instead of racing its own disconnect-epoch bump.
            let mut sink = Vec::new();
            let _ = socket.read_to_end(&mut sink).await;
        });

        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path(), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let mut link_config = MavlinkLinkConfig::sitl(address);
        link_config.heartbeat_interval = Duration::from_millis(10);
        let (link, link_task) = start_link(link_config, journal.clone());

        timeout(Duration::from_secs(2), async {
            let mut status = link.subscribe_status();
            while !status.borrow().ready {
                status.changed().await.expect("status update");
            }
        })
        .await
        .expect("link ready");

        let current_generation = format!("v1:{run_id}:1");
        let app = router(journal.clone(), Some(link));

        let ok = app
            .clone()
            .oneshot(
                Request::get(format!(
                    "/v1/mavlink/messages?after=v1:0&expected_generation={current_generation}"
                ))
                .body(Body::empty())
                .expect("request"),
            )
            .await
            .expect("response");
        assert_eq!(ok.status(), StatusCode::OK);

        let stale = app
            .oneshot(
                Request::get(
                    "/v1/mavlink/messages?after=v1:0&expected_generation=v1:\
                     00000000-0000-0000-0000-000000000000:1",
                )
                .body(Body::empty())
                .expect("request"),
            )
            .await
            .expect("response");
        assert_eq!(stale.status(), StatusCode::CONFLICT);
        let body = to_bytes(stale.into_body(), usize::MAX)
            .await
            .expect("conflict body");
        let value: Value = serde_json::from_slice(&body).expect("conflict json");
        assert_eq!(value["error"], "generation_changed");
        assert_eq!(value["current_generation"], current_generation);
        assert_eq!(
            value["expected_generation"],
            "v1:00000000-0000-0000-0000-000000000000:1"
        );
        assert!(value["cursor"].as_str().is_some());

        link_task.abort();
        peer.abort();
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn transfer_endpoints_start_poll_and_cancel_a_job() {
        let server = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("test listener");
        let address = server.local_addr().expect("listener address");
        // The vehicle heartbeats but never answers FTP, so the job stays running.
        let peer = tokio::spawn(async move {
            let (mut socket, _) = server.accept().await.expect("accept link");
            socket
                .write_all(&heartbeat_frame(1, 1, 1))
                .await
                .expect("send vehicle heartbeat");
            let mut sink = Vec::new();
            let _ = socket.read_to_end(&mut sink).await;
        });

        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path(), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        let mut link_config = MavlinkLinkConfig::sitl(address);
        link_config.heartbeat_interval = Duration::from_millis(10);
        let (link, link_task) = start_link(link_config, journal.clone());
        timeout(Duration::from_secs(2), async {
            let mut status = link.subscribe_status();
            while !status.borrow().ready {
                status.changed().await.expect("status update");
            }
        })
        .await
        .expect("link ready");
        let app = router(journal.clone(), Some(link));

        async fn call(app: &Router, request: Request<Body>) -> (StatusCode, Value) {
            let response = app.clone().oneshot(request).await.expect("response");
            let status = response.status();
            let body = to_bytes(response.into_body(), usize::MAX)
                .await
                .expect("body");
            (status, serde_json::from_slice(&body).unwrap_or(Value::Null))
        }

        let (status, started) = call(
            &app,
            Request::post("/v1/mavlink/transfers")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(
                    json!({"kind": "ftp_download", "path": "/APM/LOGS/1.BIN"}).to_string(),
                ))
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::ACCEPTED);
        let id = started["id"].as_u64().expect("transfer id");
        assert_eq!(started["kind"], "ftp_download");

        let (status, _) = call(
            &app,
            Request::post("/v1/mavlink/transfers")
                .header(CONTENT_TYPE, "application/json")
                .body(Body::from(
                    json!({"kind": "ftp_download", "path": ""}).to_string(),
                ))
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);

        let (status, listed) = call(
            &app,
            Request::get("/v1/mavlink/transfers")
                .body(Body::empty())
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(listed["transfers"][0]["id"], id);

        let (status, _) = call(
            &app,
            Request::get(format!("/v1/mavlink/transfers/{id}/content"))
                .body(Body::empty())
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);

        let (status, _) = call(
            &app,
            Request::get("/v1/mavlink/transfers/9999")
                .body(Body::empty())
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::NOT_FOUND);

        let (status, _) = call(
            &app,
            Request::delete(format!("/v1/mavlink/transfers/{id}"))
                .body(Body::empty())
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::ACCEPTED);

        timeout(Duration::from_secs(3), async {
            loop {
                let (_, info) = call(
                    &app,
                    Request::get(format!("/v1/mavlink/transfers/{id}"))
                        .body(Body::empty())
                        .expect("request"),
                )
                .await;
                if info["state"] == "cancelled" {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        })
        .await
        .expect("transfer cancelled");

        let (status, upload) = call(
            &app,
            Request::put("/v1/mavlink/files?path=%2FAPM%2Fscripts%2Frawes.lua")
                .header(CONTENT_TYPE, "application/octet-stream")
                .body(Body::from("print('rawes')"))
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::ACCEPTED);
        assert_eq!(upload["kind"], "ftp_upload");
        assert_eq!(upload["target"], "/APM/scripts/rawes.lua");
        let upload_id = upload["id"].as_u64().expect("upload transfer id");
        let (status, _) = call(
            &app,
            Request::delete(format!("/v1/mavlink/transfers/{upload_id}"))
                .body(Body::empty())
                .expect("request"),
        )
        .await;
        assert_eq!(status, StatusCode::ACCEPTED);

        link_task.abort();
        peer.abort();
        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }

    #[tokio::test]
    async fn message_batch_collapses_state_but_preserves_events() {
        let temp = TempDir::new().expect("temp directory");
        let run_id = Uuid::new_v4();
        let config = JournalConfig::for_directory(temp.path(), run_id);
        let (journal, task) = JournalHandle::start(config).await.expect("journal");
        for payload in [
            mavlink_frame(
                30,
                "ATTITUDE",
                Map::from_iter([("roll".to_owned(), json!(1.0))]),
            ),
            mavlink_frame(
                253,
                "STATUSTEXT",
                Map::from_iter([("text".to_owned(), json!("first"))]),
            ),
            mavlink_frame(
                30,
                "ATTITUDE",
                Map::from_iter([("roll".to_owned(), json!(2.0))]),
            ),
            mavlink_frame(
                253,
                "STATUSTEXT",
                Map::from_iter([("text".to_owned(), json!("second"))]),
            ),
        ] {
            journal
                .append(RecordPayload::MavlinkFrame(payload), None)
                .await
                .expect("MAVLink frame");
        }
        let app = router(journal.clone(), None);

        let response = app
            .oneshot(
                Request::get("/v1/mavlink/messages?after=v1:0&limit=10&collapse=true")
                    .body(Body::empty())
                    .expect("request"),
            )
            .await
            .expect("response");
        let body = to_bytes(response.into_body(), usize::MAX)
            .await
            .expect("response body");
        let batch: Value = serde_json::from_slice(&body).expect("message batch");

        assert_eq!(batch["next_cursor"], "v1:4");
        assert_eq!(batch["records"].as_array().map(Vec::len), Some(3));
        assert_eq!(batch["records"][0]["fields"]["text"], "first");
        assert_eq!(batch["records"][1]["message"], "ATTITUDE");
        assert_eq!(batch["records"][1]["fields"]["roll"], 2.0);
        assert_eq!(batch["records"][2]["fields"]["text"], "second");

        journal.shutdown().await.expect("shutdown");
        task.await.expect("journal task");
    }
}
