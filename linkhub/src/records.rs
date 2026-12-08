use std::{
    hash::{Hash, Hasher},
    time::{SystemTime, UNIX_EPOCH},
};

use base64::{Engine as _, engine::general_purpose::STANDARD as BASE64};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value, json};
use uuid::Uuid;

pub const SCHEMA_VERSION: u16 = 2;

#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    Rx,
    Tx,
}

#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DiagnosticLevel {
    Trace,
    Debug,
    Info,
    Warning,
    Error,
    Critical,
}

#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SimTimeQuality {
    Exact,
    LastObserved,
    Estimated,
}

#[derive(Clone, Copy, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
pub struct SimClock {
    pub epoch: u64,
    pub time_boot_ms: Option<u64>,
    pub quality: Option<SimTimeQuality>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct DiagnosticEvent {
    #[serde(default = "schema_version")]
    pub schema_version: u16,
    pub run_id: Uuid,
    pub source: String,
    pub source_instance: String,
    pub source_sequence: u64,
    pub source_wall_time_ns: u64,
    pub source_monotonic_ns: Option<u64>,
    pub sim_time_ns: Option<u64>,
    pub sim_time_quality: Option<SimTimeQuality>,
    pub level: DiagnosticLevel,
    pub category: String,
    pub event: String,
    pub message: String,
    pub correlation_id: Option<Uuid>,
    pub causation_id: Option<Uuid>,
    #[serde(default)]
    pub fields: Map<String, Value>,
    #[serde(default)]
    pub related_records: Vec<u64>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct MavlinkFrame {
    pub link_id: String,
    pub direction: Direction,
    pub protocol_version: u8,
    pub sequence: u8,
    pub system_id: u8,
    pub component_id: u8,
    pub message_id: u32,
    pub message_name: String,
    #[serde(default)]
    pub fields: Map<String, Value>,
    pub signed: bool,
    #[serde(with = "serde_bytes")]
    pub frame: Vec<u8>,
}

#[derive(Clone, Debug, Eq)]
pub struct MavlinkStateKey {
    link_id: String,
    direction: Direction,
    system_id: u8,
    component_id: u8,
    message_id: u32,
    discriminator: Option<String>,
}

impl PartialEq for MavlinkStateKey {
    fn eq(&self, other: &Self) -> bool {
        self.link_id == other.link_id
            && self.direction == other.direction
            && self.system_id == other.system_id
            && self.component_id == other.component_id
            && self.message_id == other.message_id
            && self.discriminator == other.discriminator
    }
}

impl Hash for MavlinkStateKey {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.link_id.hash(state);
        self.direction.hash(state);
        self.system_id.hash(state);
        self.component_id.hash(state);
        self.message_id.hash(state);
        self.discriminator.hash(state);
    }
}

impl Hash for Direction {
    fn hash<H: Hasher>(&self, state: &mut H) {
        (*self as u8).hash(state);
    }
}

impl MavlinkFrame {
    #[must_use]
    pub fn state_key(&self) -> Option<MavlinkStateKey> {
        let discriminator_field = match self.message_name.as_str() {
            "NAMED_VALUE_FLOAT" | "NAMED_VALUE_INT" | "DEBUG_VECT" => Some("name"),
            "DEBUG_FLOAT_ARRAY" => Some("array_id"),
            "PID_TUNING" => Some("axis"),
            "BATTERY_STATUS" => Some("id"),
            _ if is_snapshot_message(&self.message_name) => None,
            _ => return None,
        };
        let discriminator = discriminator_field
            .and_then(|field| self.fields.get(field))
            .map(Value::to_string);
        if discriminator_field.is_some() && discriminator.is_none() {
            return None;
        }
        Some(MavlinkStateKey {
            link_id: self.link_id.clone(),
            direction: self.direction,
            system_id: self.system_id,
            component_id: self.component_id,
            message_id: self.message_id,
            discriminator,
        })
    }
}

fn is_snapshot_message(message_name: &str) -> bool {
    matches!(
        message_name,
        "HEARTBEAT"
            | "SYS_STATUS"
            | "SYSTEM_TIME"
            | "GPS_RAW_INT"
            | "RAW_IMU"
            | "SCALED_IMU"
            | "SCALED_IMU2"
            | "SCALED_IMU3"
            | "SCALED_PRESSURE"
            | "SCALED_PRESSURE2"
            | "SCALED_PRESSURE3"
            | "ATTITUDE"
            | "ATTITUDE_QUATERNION"
            | "LOCAL_POSITION_NED"
            | "GLOBAL_POSITION_INT"
            | "RC_CHANNELS"
            | "RC_CHANNELS_RAW"
            | "SERVO_OUTPUT_RAW"
            | "VFR_HUD"
            | "HIGHRES_IMU"
            | "ATTITUDE_TARGET"
            | "POSITION_TARGET_LOCAL_NED"
            | "POSITION_TARGET_GLOBAL_INT"
            | "ESTIMATOR_STATUS"
            | "VIBRATION"
            | "HOME_POSITION"
            | "EXTENDED_SYS_STATE"
            | "ESC_TELEMETRY_1_TO_4"
            | "ESC_TELEMETRY_5_TO_8"
            | "ESC_TELEMETRY_9_TO_12"
    )
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(tag = "type", content = "data", rename_all = "snake_case")]
pub enum RecordPayload {
    MavlinkFrame(MavlinkFrame),
    Diagnostic(Box<DiagnosticEvent>),
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct JournalRecord {
    pub schema_version: u16,
    pub sequence: u64,
    pub ingest_time_ns: u64,
    #[serde(default)]
    pub event_time: Option<crate::vehicle_clock::EventTime>,
    pub correlation_id: Option<Uuid>,
    pub sim_clock: SimClock,
    pub payload: RecordPayload,
}

impl JournalRecord {
    #[must_use]
    pub fn new(
        sequence: u64,
        ingest_time_ns: u64,
        correlation_id: Option<Uuid>,
        sim_clock: SimClock,
        payload: RecordPayload,
    ) -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            sequence,
            ingest_time_ns,
            event_time: None,
            correlation_id,
            sim_clock,
            payload,
        }
    }
}

impl JournalRecord {
    /// Full-fidelity HTTP/JSON form used by `/v1/records` and experiment logs.
    #[must_use]
    pub fn to_api_value(&self) -> Value {
        let (kind, data) = match &self.payload {
            RecordPayload::Diagnostic(event) => (
                "diagnostic.event",
                serde_json::to_value(event).expect("DiagnosticEvent is serializable"),
            ),
            RecordPayload::MavlinkFrame(frame) => (
                match frame.direction {
                    Direction::Rx => "mavlink.rx",
                    Direction::Tx => "mavlink.tx",
                },
                json!({
                    "link_id": frame.link_id,
                    "direction": frame.direction,
                    "protocol_version": frame.protocol_version,
                    "sequence": frame.sequence,
                    "system_id": frame.system_id,
                    "component_id": frame.component_id,
                    "message_id": frame.message_id,
                    "message_name": frame.message_name,
                    "fields": frame.fields,
                    "signed": frame.signed,
                    "frame_base64": BASE64.encode(&frame.frame),
                }),
            ),
        };
        json!({
            "schema_version": self.schema_version,
            "sequence": self.sequence,
            "cursor": format_cursor(self.sequence),
            "ingest_time_ns": self.ingest_time_ns,
            "event_time": self.event_time,
            "correlation_id": self.correlation_id,
            "sim_clock": self.sim_clock,
            "kind": kind,
            "data": data,
        })
    }
}

#[must_use]
pub fn format_cursor(sequence: u64) -> String {
    format!("v1:{sequence}")
}

const fn schema_version() -> u16 {
    SCHEMA_VERSION
}

#[must_use]
pub fn wall_time_ns() -> u64 {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    u64::try_from(nanos).unwrap_or(u64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(message_name: &str, fields: Value) -> MavlinkFrame {
        MavlinkFrame {
            link_id: "link".to_owned(),
            direction: Direction::Rx,
            protocol_version: 2,
            sequence: 0,
            system_id: 1,
            component_id: 1,
            message_id: 350,
            message_name: message_name.to_owned(),
            fields: fields.as_object().expect("fields").clone(),
            signed: false,
            frame: Vec::new(),
        }
    }

    #[test]
    fn debug_float_arrays_collapse_per_array_id() {
        let first = frame("DEBUG_FLOAT_ARRAY", json!({"array_id": 1, "data": [1.0]}));
        let newer = frame("DEBUG_FLOAT_ARRAY", json!({"array_id": 1, "data": [2.0]}));
        let other = frame("DEBUG_FLOAT_ARRAY", json!({"array_id": 2, "data": [1.0]}));
        let key = first.state_key().expect("array state key");
        assert_eq!(Some(key.clone()), newer.state_key());
        assert_ne!(Some(key), other.state_key());
    }

    #[test]
    fn debug_float_array_without_array_id_is_not_collapsed() {
        assert!(
            frame("DEBUG_FLOAT_ARRAY", json!({"data": [1.0]}))
                .state_key()
                .is_none()
        );
    }
}
