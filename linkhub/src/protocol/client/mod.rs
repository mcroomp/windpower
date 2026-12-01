use std::{collections::BTreeMap, sync::Arc, time::Duration};

use mavlink_protocol::codec::{
    MavMessage,
    dialect::{
        AUTOPILOT_VERSION_DATA, COMMAND_ACK_DATA, COMMAND_LONG_DATA, MavCmd, MavParamType,
        MavProtocolCapability, MavResult, PARAM_REQUEST_LIST_DATA, PARAM_REQUEST_READ_DATA,
        PARAM_SET_DATA, PARAM_VALUE_DATA,
    },
    json as dialect_json, message_id_from_name,
};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value, json};
use tokio::{
    sync::{Mutex, MutexGuard, broadcast},
    time,
};

use super::{
    dataflash::DataFlashError,
    ftp_read::FtpReadError,
    mavftp::MavFtpError,
    transport::{ReceivedMessage, Transport, TransportError},
};
use mavlink_protocol::types::CharArray;

mod files;
mod logs;
mod param_pack;
mod parameter_value;
mod transfer;
pub use param_pack::{PARAM_PACK_PATH, PackedParameter, decode_param_pack};
pub use parameter_value::ParameterValue;
pub use transfer::{TransferError, TransferObserver, TransferSummary};

#[cfg(test)]
mod transport_tests;

// ArduPilot still answers the superseded MAV_CMD_GET_MESSAGE_INTERVAL; it
// returns the interval as a MESSAGE_INTERVAL message.
#[allow(deprecated)]
const GET_MESSAGE_INTERVAL: MavCmd = MavCmd::MAV_CMD_GET_MESSAGE_INTERVAL;

// Bit 2: the dialect deprecates PARAM_FLOAT, but it is a different bit from its
// suggested replacement PARAM_ENCODE_C_CAST (131072), and vehicles still set it.
#[allow(deprecated)]
const PARAM_FLOAT: MavProtocolCapability =
    MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT;

struct ProtocolClient {
    link: Arc<dyn Transport>,
    command_lock: Arc<Mutex<()>>,
    ftp_sequence: Arc<Mutex<u16>>,
    log_lock: Arc<Mutex<()>>,
}

#[derive(Clone, Debug, Serialize)]
pub struct CommandResult {
    #[serde(with = "dialect_json::command")]
    pub command: MavCmd,
    #[serde(with = "dialect_json::result")]
    pub result: MavResult,
    pub progress: u8,
    pub status: &'static str,
    pub after_cursor: String,
}

#[derive(Clone, Debug, Serialize)]
pub struct ParameterResult {
    pub name: String,
    #[serde(flatten)]
    pub value: ParameterValue,
    pub index: i64,
    pub count: u64,
    pub after_cursor: String,
}

/// One requested parameter write with its type encoded by the value.
#[derive(Clone, Debug, Deserialize)]
pub struct ParameterSetting {
    pub name: String,
    #[serde(flatten)]
    pub value: ParameterValue,
}

#[derive(Debug, thiserror::Error)]
pub enum OperationError {
    #[error(transparent)]
    Link(#[from] TransportError),
    #[error("MAVLink operation timed out")]
    Timeout,
    #[error("MAVLink receive stream closed")]
    ReceiveClosed,
    #[error("MAVLink receive stream lagged by {0} messages")]
    ReceiveLagged(u64),
    #[error("invalid operation: {0}")]
    Invalid(String),
    #[error("MAVLink resource was not found: {0}")]
    NotFound(String),
    #[error(transparent)]
    MavFtp(#[from] MavFtpError),
    #[error(transparent)]
    FtpRead(#[from] FtpReadError),
    #[error(transparent)]
    DataFlash(#[from] DataFlashError),
    #[error("{primary}; cleanup failed: {cleanup}")]
    Cleanup {
        primary: Box<OperationError>,
        cleanup: Box<OperationError>,
    },
}

/// Creates a shared protocol implementation; clones share locks and sequence state.
#[must_use]
pub fn new_protocol(transport: Arc<dyn Transport>, initial_ftp_sequence: u16) -> Arc<dyn Protocol> {
    Arc::new(ProtocolClient::new(transport, initial_ftp_sequence))
}

/// Asynchronous MAVLink operations with typed results and erased futures.
#[async_trait::async_trait]
pub trait Protocol: Send + Sync {
    async fn command(
        &self,
        command: MavCmd,
        params: &[f64],
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<CommandResult, OperationError>;

    async fn get_parameter(
        &self,
        name: &str,
        timeout: Duration,
    ) -> Result<ParameterResult, OperationError>;

    async fn get_parameters(
        &self,
        names: &[String],
        timeout: Duration,
        retries: usize,
    ) -> Result<Vec<ParameterResult>, OperationError>;

    async fn set_parameter(
        &self,
        name: &str,
        value: ParameterValue,
        timeout: Duration,
    ) -> Result<ParameterResult, OperationError>;

    async fn set_parameters(
        &self,
        parameters: &[ParameterSetting],
        timeout: Duration,
        retries: usize,
    ) -> Result<Vec<ParameterResult>, OperationError>;

    async fn request_message(
        &self,
        message: &str,
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<Value, OperationError>;

    async fn message_interval(
        &self,
        message: &str,
        timeout: Duration,
    ) -> Result<Value, OperationError>;

    async fn set_message_rates(
        &self,
        rates: &Map<String, Value>,
        timeout: Duration,
    ) -> Result<Vec<Value>, OperationError>;

    async fn list_parameters(
        &self,
        timeout: Duration,
    ) -> Result<Vec<ParameterResult>, OperationError>;

    async fn autopilot_version(
        &self,
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<Value, OperationError>;

    async fn capabilities(&self, timeout: Duration) -> Result<Value, OperationError>;

    async fn list_files(&self, path: &str, timeout: Duration)
    -> Result<Vec<Value>, OperationError>;

    async fn remove_file(&self, path: &str, timeout: Duration) -> Result<(), OperationError>;

    async fn create_directory(&self, path: &str, timeout: Duration)
    -> Result<bool, OperationError>;

    /// The stall timeout bounds time without gaining a contiguous byte.
    async fn download_file(
        &self,
        handle: &dyn TransferObserver,
        path: &str,
        verify_crc: bool,
        stall_timeout: Duration,
        summary: &mut TransferSummary,
    ) -> Result<Vec<u8>, TransferError>;

    /// Uploads and verifies the remote CRC before reporting success.
    async fn upload_file(
        &self,
        handle: &dyn TransferObserver,
        path: &str,
        content: Vec<u8>,
        stall_timeout: Duration,
        summary: &mut TransferSummary,
    ) -> Result<(), TransferError>;

    async fn list_logs(&self, timeout: Duration) -> Result<Vec<Value>, OperationError>;

    /// Repeats requests after `packet_timeout`, failing after `max_retries`
    /// repeats without progress.
    async fn download_log(
        &self,
        handle: &dyn TransferObserver,
        log_id: u16,
        packet_timeout: Duration,
        max_retries: u32,
        summary: &mut TransferSummary,
    ) -> Result<Vec<u8>, TransferError>;
}

#[async_trait::async_trait]
impl Protocol for ProtocolClient {
    #[inline(never)]
    async fn get_parameters(
        &self,
        names: &[String],
        timeout: Duration,
        retries: usize,
    ) -> Result<Vec<ParameterResult>, OperationError> {
        let deadline = time::Instant::now() + timeout;
        let (target_system, target_component) = self.targets(None, None);
        let mut requests = Vec::with_capacity(names.len());
        for name in names {
            let name = normalize_parameter_name(name)?;
            if requests.iter().any(|(existing, _)| existing == &name) {
                return Err(OperationError::Invalid(format!(
                    "duplicate parameter {name}"
                )));
            }
            let request = MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                param_index: -1,
                target_system,
                target_component,
                param_id: CharArray::from(name.as_str()),
            });
            requests.push((name, request));
        }
        self.parameter_batch(requests, deadline, retries).await
    }

    #[inline(never)]
    async fn command(
        &self,
        command: MavCmd,
        params: &[f64],
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<CommandResult, OperationError> {
        if params.len() > 7 {
            return Err(OperationError::Invalid(
                "commands accept at most seven parameters".to_owned(),
            ));
        }
        let deadline = time::Instant::now() + timeout;
        let _guard = lock_until(&self.command_lock, deadline).await?;
        let (target_system, target_component) = self.targets(target_system, target_component);

        let mut receiver = self.link.subscribe_messages();
        let mut confirmation = 0_u8;
        let message = loop {
            self.link
                .send_message(
                    command_long(
                        command,
                        params,
                        target_system,
                        target_component,
                        confirmation,
                    ),
                    None,
                    None,
                )
                .await?;
            let remaining = deadline.saturating_duration_since(time::Instant::now());
            if remaining.is_zero() {
                return Err(OperationError::Timeout);
            }
            match wait_for_message(
                &mut receiver,
                remaining.min(Duration::from_secs(1)),
                |message| acknowledges(message, command),
            )
            .await
            {
                Ok(message) => break message,
                Err(OperationError::Timeout) if time::Instant::now() < deadline => {
                    confirmation = confirmation.saturating_add(1);
                }
                Err(error) => return Err(error),
            }
        };
        let ack = command_ack(&message).expect("wait predicate selected a COMMAND_ACK");
        Ok(CommandResult {
            command,
            result: ack.result,
            progress: ack.progress,
            status: "acknowledged",
            after_cursor: message.cursor.clone(),
        })
    }

    #[inline(never)]
    async fn get_parameter(
        &self,
        name: &str,
        timeout: Duration,
    ) -> Result<ParameterResult, OperationError> {
        let deadline = time::Instant::now() + timeout;
        self.parameter_transaction(name, None, deadline).await
    }

    #[inline(never)]
    async fn set_parameter(
        &self,
        name: &str,
        value: ParameterValue,
        timeout: Duration,
    ) -> Result<ParameterResult, OperationError> {
        let deadline = time::Instant::now() + timeout;
        self.parameter_transaction(name, Some(value), deadline)
            .await
    }

    #[inline(never)]
    async fn set_parameters(
        &self,
        parameters: &[ParameterSetting],
        timeout: Duration,
        retries: usize,
    ) -> Result<Vec<ParameterResult>, OperationError> {
        let deadline = time::Instant::now() + timeout;
        if parameters.is_empty() {
            return Ok(Vec::new());
        }
        let (target_system, target_component) = self.targets(None, None);
        let mut requests = Vec::with_capacity(parameters.len());
        for parameter in parameters {
            let name = normalize_parameter_name(&parameter.name)?;
            if requests.iter().any(|(existing, _)| existing == &name) {
                return Err(OperationError::Invalid(format!(
                    "duplicate parameter {name}"
                )));
            }
            parameter.value.encode_classic()?;
            let request = param_set(&name, parameter.value, target_system, target_component)?;
            requests.push((name, request));
        }

        self.parameter_batch(requests, deadline, retries).await
    }

    #[inline(never)]
    async fn request_message(
        &self,
        message: &str,
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<Value, OperationError> {
        let message_name = message.to_uppercase();
        let (ack, response) = self
            .request_response(&message_name, target_system, target_component, timeout)
            .await?;
        Ok(json!({
            "message": message_name,
            "system_id": response.system_id,
            "component_id": response.component_id,
            "fields": response.fields,
            "ack_cursor": ack.cursor,
            "after_cursor": response.cursor,
        }))
    }

    #[inline(never)]
    async fn message_interval(
        &self,
        message: &str,
        timeout: Duration,
    ) -> Result<Value, OperationError> {
        let message_name = message.to_uppercase();
        let message_id = message_id_from_name(&message_name).ok_or_else(|| {
            OperationError::Invalid(format!("unknown MAVLink message {message:?}"))
        })?;
        let deadline = time::Instant::now() + timeout;
        let _guard = lock_until(&self.command_lock, deadline).await?;
        let (target_system, target_component) = self.targets(None, None);
        let mut receiver = self.link.subscribe_messages();
        self.send_command_long(
            GET_MESSAGE_INTERVAL,
            &[f64::from(message_id)],
            target_system,
            target_component,
        )
        .await?;
        let (ack, response) = wait_for_command_response(
            &mut receiver,
            remaining_until(deadline)?,
            GET_MESSAGE_INTERVAL,
            |candidate| {
                matches!(
                    &candidate.message,
                    MavMessage::MESSAGE_INTERVAL(interval)
                        if u32::from(interval.message_id) == message_id
                )
            },
        )
        .await?;
        ensure_accepted(&ack, &format!("interval request for {message_name}"))?;
        let MavMessage::MESSAGE_INTERVAL(interval) = &response.message else {
            return Err(OperationError::Invalid(
                "MESSAGE_INTERVAL is invalid".to_owned(),
            ));
        };
        let interval_us = i64::from(interval.interval_us);
        Ok(json!({
            "message": message_name,
            "message_id": message_id,
            "interval_us": interval_us,
            "rate_hz": if interval_us > 0 {
                Some(1_000_000.0 / interval_us as f64)
            } else {
                None
            },
            "ack_cursor": ack.cursor,
            "after_cursor": response.cursor,
        }))
    }

    #[inline(never)]
    async fn set_message_rates(
        &self,
        rates: &Map<String, Value>,
        timeout: Duration,
    ) -> Result<Vec<Value>, OperationError> {
        let mut configured = Vec::with_capacity(rates.len());
        for (requested_name, rate) in rates {
            let message_name = requested_name.to_uppercase();
            let message_id = message_id_from_name(&message_name).ok_or_else(|| {
                OperationError::Invalid(format!("unknown MAVLink message {requested_name:?}"))
            })?;
            let (rate_hz, interval_us) = if rate.is_null() {
                (Value::Null, 0_i64)
            } else {
                let rate_hz = rate.as_f64().ok_or_else(|| {
                    OperationError::Invalid(format!(
                        "rate for {requested_name} must be numeric or null"
                    ))
                })?;
                let interval = if rate_hz == 0.0 {
                    -1
                } else if rate_hz > 0.0 {
                    (1_000_000.0 / rate_hz).round() as i64
                } else {
                    return Err(OperationError::Invalid(format!(
                        "rate for {requested_name} cannot be negative"
                    )));
                };
                (Value::from(rate_hz), interval)
            };
            let result = self
                .command(
                    MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                    &[f64::from(message_id), interval_us as f64],
                    None,
                    None,
                    timeout,
                )
                .await?;
            if result.result != MavResult::MAV_RESULT_ACCEPTED {
                return Err(OperationError::Invalid(format!(
                    "vehicle rejected {message_name} rate with {:?}",
                    result.result
                )));
            }
            configured.push(json!({
                "message": message_name,
                "rate_hz": rate_hz,
                "interval_us": interval_us,
                "after_cursor": result.after_cursor,
            }));
        }
        Ok(configured)
    }

    #[inline(never)]
    async fn list_parameters(
        &self,
        timeout: Duration,
    ) -> Result<Vec<ParameterResult>, OperationError> {
        let deadline = time::Instant::now() + timeout;
        let (target_system, target_component) = self.targets(None, None);
        let mut receiver = self.link.subscribe_messages();
        self.link
            .send_message(
                MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
                    target_system,
                    target_component,
                }),
                None,
                None,
            )
            .await?;

        let mut parameters = BTreeMap::new();
        loop {
            let remaining = deadline.saturating_duration_since(time::Instant::now());
            if remaining.is_zero() {
                return Err(OperationError::Timeout);
            }

            let message = recv_message(&mut receiver, remaining).await?;
            if param_value(&message).is_none()
                || message.system_id != target_system
                || message.component_id != target_component
            {
                continue;
            }
            let result = parameter_result(&message)?;
            let expected = result.count as usize;
            parameters.insert(result.name.clone(), result);
            if parameters.len() >= expected {
                return Ok(parameters.into_values().collect());
            }
        }
    }

    #[inline(never)]
    async fn autopilot_version(
        &self,
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<Value, OperationError> {
        let (ack, response) = self
            .request_response(
                "AUTOPILOT_VERSION",
                target_system,
                target_component,
                timeout,
            )
            .await?;
        let version = autopilot_version_data(&response)?;
        let mut result = json!({
            "message": "AUTOPILOT_VERSION",
            "system_id": response.system_id,
            "component_id": response.component_id,
            "fields": response.fields,
            "ack_cursor": ack.cursor,
            "after_cursor": response.cursor,
        });
        let object = result.as_object_mut().expect("version result is an object");
        object.extend(response.fields.clone());
        object.insert(
            "capability_names".to_owned(),
            capability_names(version.capabilities),
        );
        Ok(result)
    }

    #[inline(never)]
    async fn capabilities(&self, timeout: Duration) -> Result<Value, OperationError> {
        let (_, response) = self
            .request_response("AUTOPILOT_VERSION", None, None, timeout)
            .await?;
        let version = autopilot_version_data(&response)?;
        let capabilities = version.capabilities;
        Ok(json!({
            "system_id": response.system_id,
            "component_id": response.component_id,
            "capabilities": dialect_json::capabilities::to_value(&capabilities)
                .expect("capabilities are serializable"),
            "capability_names": capability_names(capabilities),
            "services": capability_services(capabilities),
            "firmware": {
                "flight_sw_version": version.flight_sw_version,
                "middleware_sw_version": version.middleware_sw_version,
                "os_sw_version": version.os_sw_version,
                "board_version": version.board_version,
                "vendor_id": version.vendor_id,
                "product_id": version.product_id,
                "uid": version.uid,
            },
        }))
    }

    #[inline(never)]
    async fn list_files(
        &self,
        path: &str,
        timeout: Duration,
    ) -> Result<Vec<Value>, OperationError> {
        self.list_files_inner(path, timeout).await
    }

    #[inline(never)]
    async fn remove_file(&self, path: &str, timeout: Duration) -> Result<(), OperationError> {
        self.remove_file_inner(path, timeout).await
    }

    #[inline(never)]
    async fn create_directory(
        &self,
        path: &str,
        timeout: Duration,
    ) -> Result<bool, OperationError> {
        self.create_directory_inner(path, timeout).await
    }

    #[inline(never)]
    async fn download_file(
        &self,
        handle: &dyn TransferObserver,
        path: &str,
        verify_crc: bool,
        stall_timeout: Duration,
        summary: &mut TransferSummary,
    ) -> Result<Vec<u8>, TransferError> {
        self.download_file_inner(handle, path, verify_crc, stall_timeout, summary)
            .await
    }

    #[inline(never)]
    async fn upload_file(
        &self,
        handle: &dyn TransferObserver,
        path: &str,
        content: Vec<u8>,
        stall_timeout: Duration,
        summary: &mut TransferSummary,
    ) -> Result<(), TransferError> {
        self.upload_file_inner(handle, path, content, stall_timeout, summary)
            .await
    }

    #[inline(never)]
    async fn list_logs(&self, timeout: Duration) -> Result<Vec<Value>, OperationError> {
        self.list_logs_inner(timeout).await
    }

    #[inline(never)]
    async fn download_log(
        &self,
        handle: &dyn TransferObserver,
        log_id: u16,
        packet_timeout: Duration,
        max_retries: u32,
        summary: &mut TransferSummary,
    ) -> Result<Vec<u8>, TransferError> {
        self.download_log_inner(handle, log_id, packet_timeout, max_retries, summary)
            .await
    }
}

impl ProtocolClient {
    #[must_use]
    fn new(link: Arc<dyn Transport>, initial_ftp_sequence: u16) -> Self {
        Self {
            link,
            command_lock: Arc::new(Mutex::new(())),
            ftp_sequence: Arc::new(Mutex::new(initial_ftp_sequence)),
            log_lock: Arc::new(Mutex::new(())),
        }
    }

    async fn parameter_batch(
        &self,
        requests: Vec<(String, MavMessage)>,
        deadline: time::Instant,
        retries: usize,
    ) -> Result<Vec<ParameterResult>, OperationError> {
        let (target_system, target_component) = self.targets(None, None);
        let mut receiver = self.link.subscribe_messages();
        let mut pending: BTreeMap<_, _> = requests
            .iter()
            .map(|(name, request)| (name.clone(), request.clone()))
            .collect();
        let mut results = BTreeMap::new();
        for attempt in 0..=retries {
            if pending.is_empty() {
                break;
            }
            let remaining = remaining_until(deadline)?;
            let attempt_deadline = time::Instant::now()
                + remaining.div_f64((retries.saturating_sub(attempt).saturating_add(1)) as f64);
            for request in pending.values() {
                time::timeout_at(
                    deadline,
                    self.link.send_message(request.clone(), None, None),
                )
                .await
                .map_err(|_| OperationError::Timeout)??;
            }
            while !pending.is_empty() {
                let remaining = attempt_deadline.saturating_duration_since(time::Instant::now());
                if remaining.is_zero() {
                    break;
                }
                let message = match recv_message(&mut receiver, remaining).await {
                    Ok(message) => message,
                    Err(OperationError::Timeout) => break,
                    Err(error) => return Err(error),
                };
                let Some(value) = param_value(&message) else {
                    continue;
                };
                if message.system_id != target_system || message.component_id != target_component {
                    continue;
                }
                let name = value.param_id.to_str().map_err(|error| {
                    OperationError::Invalid(format!("invalid parameter name: {error}"))
                })?;
                let Some(request) = pending.get(name) else {
                    continue;
                };
                let result = parameter_result(&message)?;
                if let MavMessage::PARAM_SET(request) = request
                    && result.value.encode_classic()? != request.param_value
                {
                    continue;
                }
                pending.remove(&result.name);
                results.insert(result.name.clone(), result);
            }
        }
        if !pending.is_empty() {
            return Err(OperationError::Timeout);
        }
        requests
            .iter()
            .map(|(name, _)| {
                results
                    .remove(name)
                    .ok_or_else(|| OperationError::Invalid(format!("missing result for {name}")))
            })
            .collect()
    }

    async fn parameter_transaction(
        &self,
        name: &str,
        value: Option<ParameterValue>,
        deadline: time::Instant,
    ) -> Result<ParameterResult, OperationError> {
        let normalized = normalize_parameter_name(name)?;
        let (target_system, target_component) = self.targets(None, None);
        let request = match value {
            Some(value) => param_set(&normalized, value, target_system, target_component)?,
            None => MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                param_index: -1,
                target_system,
                target_component,
                param_id: CharArray::from(normalized.as_str()),
            }),
        };
        let mut receiver = self.link.subscribe_messages();
        loop {
            remaining_until(deadline)?;
            self.link.send_message(request.clone(), None, None).await?;
            match wait_for_parameter(
                &mut receiver,
                remaining_until(deadline)?.min(Duration::from_secs(1)),
                &normalized,
                (target_system, target_component),
                value,
            )
            .await
            {
                Ok(result) => return Ok(result),
                Err(OperationError::Timeout) if time::Instant::now() < deadline => {}
                Err(error) => return Err(error),
            }
        }
    }

    /// Sends `MAV_CMD_REQUEST_MESSAGE` and returns the acknowledgement together
    /// with the requested message.
    async fn request_response(
        &self,
        message_name: &str,
        target_system: Option<u8>,
        target_component: Option<u8>,
        timeout: Duration,
    ) -> Result<(Arc<ReceivedMessage>, Arc<ReceivedMessage>), OperationError> {
        let message_id = message_id_from_name(message_name).ok_or_else(|| {
            OperationError::Invalid(format!("unknown MAVLink message {message_name:?}"))
        })?;
        let deadline = time::Instant::now() + timeout;
        let _guard = lock_until(&self.command_lock, deadline).await?;
        let (target_system, target_component) = self.targets(target_system, target_component);
        let mut receiver = self.link.subscribe_messages();
        self.send_command_long(
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            &[f64::from(message_id)],
            target_system,
            target_component,
        )
        .await?;
        let (ack, response) = wait_for_command_response(
            &mut receiver,
            remaining_until(deadline)?,
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            |candidate| {
                candidate.name == message_name
                    && candidate.system_id == target_system
                    && (target_component == 0 || candidate.component_id == target_component)
            },
        )
        .await?;
        ensure_accepted(&ack, &format!("request for {message_name}"))?;
        Ok((ack, response))
    }

    fn targets(&self, target_system: Option<u8>, target_component: Option<u8>) -> (u8, u8) {
        let (system, component) = self.link.target();
        (
            target_system.unwrap_or(if system == 0 { 1 } else { system }),
            target_component.unwrap_or(if component == 0 { 1 } else { component }),
        )
    }

    async fn send_command_long(
        &self,
        command: MavCmd,
        params: &[f64],
        target_system: u8,
        target_component: u8,
    ) -> Result<(), OperationError> {
        self.link
            .send_message(
                command_long(command, params, target_system, target_component, 0),
                None,
                None,
            )
            .await
            .map_err(OperationError::from)
    }
}

async fn lock_until<'a>(
    lock: &'a Mutex<()>,
    deadline: time::Instant,
) -> Result<MutexGuard<'a, ()>, OperationError> {
    time::timeout_at(deadline, lock.lock())
        .await
        .map_err(|_| OperationError::Timeout)
}

fn remaining_until(deadline: time::Instant) -> Result<Duration, OperationError> {
    let remaining = deadline.saturating_duration_since(time::Instant::now());
    if remaining.is_zero() {
        Err(OperationError::Timeout)
    } else {
        Ok(remaining)
    }
}

async fn wait_for_message(
    receiver: &mut broadcast::Receiver<Arc<ReceivedMessage>>,
    timeout: Duration,
    predicate: impl Fn(&ReceivedMessage) -> bool,
) -> Result<Arc<ReceivedMessage>, OperationError> {
    let deadline = time::Instant::now() + timeout;
    loop {
        let remaining = deadline.saturating_duration_since(time::Instant::now());
        if remaining.is_zero() {
            return Err(OperationError::Timeout);
        }
        let message = recv_message(receiver, remaining).await?;
        if predicate(&message) {
            return Ok(message);
        }
    }
}

async fn wait_for_parameter(
    receiver: &mut broadcast::Receiver<Arc<ReceivedMessage>>,
    timeout: Duration,
    name: &str,
    target: (u8, u8),
    expected: Option<ParameterValue>,
) -> Result<ParameterResult, OperationError> {
    let deadline = time::Instant::now() + timeout;
    loop {
        let message = wait_for_message(receiver, remaining_until(deadline)?, |message| {
            parameter_matches(message, name, target.0, target.1)
        })
        .await?;
        let result = parameter_result(&message)?;
        // A concurrent read/list can publish the old value of the same parameter.
        if let Some(value) = expected
            && result.value.encode_classic()? != value.encode_classic()?
        {
            continue;
        }
        return Ok(result);
    }
}

async fn wait_for_command_response(
    receiver: &mut broadcast::Receiver<Arc<ReceivedMessage>>,
    timeout: Duration,
    command: MavCmd,
    response_predicate: impl Fn(&ReceivedMessage) -> bool,
) -> Result<(Arc<ReceivedMessage>, Arc<ReceivedMessage>), OperationError> {
    let deadline = time::Instant::now() + timeout;
    let mut acknowledgement = None;
    let mut response = None;
    loop {
        if acknowledgement.is_some() && response.is_some() {
            return Ok((
                acknowledgement.take().expect("acknowledgement is present"),
                response.take().expect("response is present"),
            ));
        }
        let remaining = deadline.saturating_duration_since(time::Instant::now());
        if remaining.is_zero() {
            return Err(OperationError::Timeout);
        }
        let message = recv_message(receiver, remaining).await?;
        if acknowledges(&message, command) {
            acknowledgement = Some(message);
        } else if response_predicate(&message) {
            response = Some(message);
        }
    }
}

async fn recv_message(
    receiver: &mut broadcast::Receiver<Arc<ReceivedMessage>>,
    timeout: Duration,
) -> Result<Arc<ReceivedMessage>, OperationError> {
    match time::timeout(timeout, receiver.recv()).await {
        Err(_) => Err(OperationError::Timeout),
        Ok(Ok(message)) => Ok(message),
        Ok(Err(broadcast::error::RecvError::Closed)) => Err(OperationError::ReceiveClosed),
        Ok(Err(broadcast::error::RecvError::Lagged(count))) => {
            Err(OperationError::ReceiveLagged(count))
        }
    }
}

fn command_long(
    command: MavCmd,
    params: &[f64],
    target_system: u8,
    target_component: u8,
    confirmation: u8,
) -> MavMessage {
    let param = |index: usize| params.get(index).copied().unwrap_or_default() as f32;
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: param(0),
        param2: param(1),
        param3: param(2),
        param4: param(3),
        param5: param(4),
        param6: param(5),
        param7: param(6),
        command,
        target_system,
        target_component,
        confirmation,
    })
}

fn param_set(
    name: &str,
    value: ParameterValue,
    target_system: u8,
    target_component: u8,
) -> Result<MavMessage, OperationError> {
    Ok(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: value.encode_classic()?,
        target_system,
        target_component,
        param_id: CharArray::from(name),
        param_type: value.param_type(),
    }))
}

fn command_ack(message: &ReceivedMessage) -> Option<&COMMAND_ACK_DATA> {
    match &message.message {
        MavMessage::COMMAND_ACK(ack) => Some(ack),
        _ => None,
    }
}

fn autopilot_version_data(
    message: &ReceivedMessage,
) -> Result<&AUTOPILOT_VERSION_DATA, OperationError> {
    match &message.message {
        MavMessage::AUTOPILOT_VERSION(version) => Ok(version),
        _ => Err(OperationError::Invalid(
            "response is not AUTOPILOT_VERSION".to_owned(),
        )),
    }
}

fn acknowledges(message: &ReceivedMessage, command: MavCmd) -> bool {
    command_ack(message).is_some_and(|ack| ack.command == command)
}

fn ensure_accepted(ack: &ReceivedMessage, what: &str) -> Result<(), OperationError> {
    let result = command_ack(ack).map_or(MavResult::MAV_RESULT_FAILED, |ack| ack.result);
    if result == MavResult::MAV_RESULT_ACCEPTED {
        Ok(())
    } else {
        Err(OperationError::Invalid(format!(
            "vehicle rejected {what} with {result:?}"
        )))
    }
}

fn param_value(message: &ReceivedMessage) -> Option<&PARAM_VALUE_DATA> {
    match &message.message {
        MavMessage::PARAM_VALUE(value) => Some(value),
        _ => None,
    }
}

fn parameter_matches(
    message: &ReceivedMessage,
    name: &str,
    target_system: u8,
    target_component: u8,
) -> bool {
    message.system_id == target_system
        && message.component_id == target_component
        && param_value(message).is_some_and(|value| value.param_id.to_str() == Ok(name))
}

fn parameter_result(message: &ReceivedMessage) -> Result<ParameterResult, OperationError> {
    let value = param_value(message)
        .ok_or_else(|| OperationError::Invalid("message is not PARAM_VALUE".to_owned()))?;
    Ok(ParameterResult {
        name: value
            .param_id
            .to_str()
            .map_err(|_| OperationError::Invalid("PARAM_VALUE param_id is not text".to_owned()))?
            .to_owned(),
        value: ParameterValue::decode_classic(value.param_value, value.param_type)?,
        index: i64::from(value.param_index),
        count: u64::from(value.param_count),
        after_cursor: message.cursor.clone(),
    })
}

fn normalize_parameter_name(name: &str) -> Result<String, OperationError> {
    let name = name.trim().to_uppercase();
    let mut characters = name.bytes();
    let valid = characters
        .next()
        .is_some_and(|character| character.is_ascii_uppercase())
        && characters.all(|character| {
            character.is_ascii_uppercase() || character.is_ascii_digit() || character == b'_'
        });
    if name.len() > 16 || !valid {
        return Err(OperationError::Invalid(
            "parameter names must match [A-Z][A-Z0-9_]{0,15}".to_owned(),
        ));
    }
    Ok(name)
}

fn capability_names(capabilities: MavProtocolCapability) -> Value {
    Value::Array(
        capabilities
            .iter_names()
            .map(|(name, _)| Value::from(name))
            .collect(),
    )
}

fn capability_services(capabilities: MavProtocolCapability) -> Value {
    json!({
        "mavftp": capabilities.contains(MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FTP),
        "mission_int": capabilities
            .contains(MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_INT),
        "parameter_float": capabilities.contains(PARAM_FLOAT),
        "command_int": capabilities
            .contains(MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_COMMAND_INT),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink_protocol::codec::message_fields;

    fn received(message: MavMessage, journal_sequence: u64) -> Arc<ReceivedMessage> {
        use mavlink_protocol::Message as _;
        Arc::new(ReceivedMessage {
            cursor: format!("v1:{journal_sequence}"),
            system_id: 1,
            component_id: 1,
            name: message.message_name().to_owned(),
            fields: message_fields(&message).expect("message fields"),
            message,
        })
    }

    fn command_ack_message(command: MavCmd, result: MavResult) -> MavMessage {
        MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            ..COMMAND_ACK_DATA::default()
        })
    }

    #[tokio::test]
    async fn command_response_accepts_response_before_acknowledgement() {
        let (sender, _) = broadcast::channel(4);
        let mut receiver = sender.subscribe();
        sender
            .send(received(
                MavMessage::AUTOPILOT_VERSION(Default::default()),
                10,
            ))
            .expect("response");
        sender
            .send(received(
                command_ack_message(
                    MavCmd::MAV_CMD_REQUEST_MESSAGE,
                    MavResult::MAV_RESULT_ACCEPTED,
                ),
                11,
            ))
            .expect("acknowledgement");

        let (acknowledgement, response) = wait_for_command_response(
            &mut receiver,
            Duration::from_millis(100),
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            |message| message.name == "AUTOPILOT_VERSION",
        )
        .await
        .expect("transaction");

        assert_eq!(acknowledgement.cursor, "v1:11");
        assert_eq!(response.cursor, "v1:10");
    }

    #[test]
    fn rejected_acknowledgement_reports_the_typed_result() {
        let ack = received(
            command_ack_message(
                MavCmd::MAV_CMD_REQUEST_MESSAGE,
                MavResult::MAV_RESULT_DENIED,
            ),
            1,
        );

        let error = ensure_accepted(&ack, "request for HOME_POSITION").unwrap_err();

        assert_eq!(
            error.to_string(),
            "invalid operation: vehicle rejected request for HOME_POSITION with MAV_RESULT_DENIED"
        );
    }

    #[tokio::test]
    async fn serialized_operation_lock_honors_deadline() {
        let lock = Mutex::new(());
        let _guard = lock.lock().await;
        let started = time::Instant::now();

        let result = lock_until(&lock, started + Duration::from_millis(25)).await;

        assert!(matches!(result, Err(OperationError::Timeout)));
        assert!(started.elapsed() < Duration::from_millis(250));
    }

    #[test]
    fn parameter_names_are_normalized_and_bounded() {
        assert_eq!(
            normalize_parameter_name(" rawes_mode ").expect("valid name"),
            "RAWES_MODE"
        );
        assert!(normalize_parameter_name("").is_err());
        assert!(normalize_parameter_name("12345678901234567").is_err());
        assert!(normalize_parameter_name("RAWES_\u{2603}").is_err());
        assert!(normalize_parameter_name("=5000").is_err());
        assert!(normalize_parameter_name("RAWES MODE").is_err());
        assert!(normalize_parameter_name("RAWES-MODE").is_err());
        assert!(normalize_parameter_name("_RAWES_MODE").is_err());
    }

    #[test]
    fn parameter_results_are_typed() {
        let message = received(
            MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                param_value: 4.5,
                param_count: 700,
                param_index: 12,
                param_id: CharArray::from("RAWES_MODE"),
                param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
            }),
            3,
        );

        let result = parameter_result(&message).expect("parameter");

        assert_eq!(result.name, "RAWES_MODE");
        assert_eq!(result.value, ParameterValue::Real32(4.5));
        assert_eq!((result.index, result.count), (12, 700));
        assert!(parameter_matches(&message, "RAWES_MODE", 1, 1));
        assert!(!parameter_matches(&message, "RAWES_OTHER", 1, 1));
    }

    #[test]
    fn capability_names_use_official_mavlink_flags() {
        let names =
            capability_names(PARAM_FLOAT | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FTP);
        let names = names.as_array().expect("names are an array");
        assert_eq!(names.len(), 2);
        assert!(names.contains(&Value::String("MAV_PROTOCOL_CAPABILITY_FTP".to_owned())));
        assert!(names.contains(&Value::String(
            "MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT".to_owned()
        )));
    }

    #[test]
    fn capability_services_map_to_their_mavlink_bits() {
        // Bits 2 (PARAM_FLOAT) and 32 (FTP): the combination a real ArduCopter reports.
        let services =
            capability_services(PARAM_FLOAT | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FTP);

        assert_eq!(
            services,
            json!({
                "mavftp": true,
                "mission_int": false,
                "parameter_float": true,
                "command_int": false,
            })
        );
        assert_eq!(PARAM_FLOAT.bits(), 2);
    }
}
