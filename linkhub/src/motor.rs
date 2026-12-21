use std::collections::VecDeque;
use std::future::Future;
use std::pin::Pin;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, Weak};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use thiserror::Error;
use tokio::sync::Mutex as AsyncMutex;
use tokio::task::JoinHandle;
use tokio::time::Instant;

use crate::journal::JournalHandle;
use crate::records::{DiagnosticEvent, DiagnosticLevel};

pub const NUS_SERVICE_UUID: &str = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
pub const NUS_RX_UUID: &str = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
const SAFE_STOP_COMMAND: &str = "S:0;E:0;B:0\n";
const PROFILE_INTERVAL: Duration = Duration::from_millis(20);
const RECONNECT_INTERVAL: Duration = Duration::from_secs(2);
// A full-scale move has 1 s acceleration, 3 s cruise, and 1 s deceleration.
const MAX_COMMAND_RATE: f64 = 25.0;
const MAX_COMMAND_ACCELERATION: f64 = 25.0;

#[derive(Clone, Copy, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum MotorDirection {
    #[default]
    Forward,
    Reverse,
}

impl MotorDirection {
    const fn wire_value(self) -> char {
        match self {
            Self::Forward => 'F',
            Self::Reverse => 'R',
        }
    }
}

#[derive(Clone, Debug)]
pub struct MotorConfig {
    pub name_prefix: String,
    pub scan_timeout: Duration,
    pub heartbeat_interval: Duration,
    pub maximum_command_timeout_ms: u64,
}

impl Default for MotorConfig {
    fn default() -> Self {
        Self {
            name_prefix: "BLDC".to_owned(),
            scan_timeout: Duration::from_secs(10),
            heartbeat_interval: Duration::from_millis(500),
            maximum_command_timeout_ms: 10_000,
        }
    }
}

impl MotorConfig {
    fn validate(&self) -> Result<(), MotorError> {
        if self.name_prefix.is_empty() {
            return Err(MotorError::InvalidConfiguration(
                "name_prefix must not be empty",
            ));
        }
        if self.scan_timeout.is_zero() {
            return Err(MotorError::InvalidConfiguration(
                "scan_timeout must be positive",
            ));
        }
        if self.heartbeat_interval.is_zero() {
            return Err(MotorError::InvalidConfiguration(
                "heartbeat_interval must be positive",
            ));
        }
        if self.maximum_command_timeout_ms == 0 {
            return Err(MotorError::InvalidConfiguration(
                "maximum_command_timeout_ms must be positive",
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct MotorDevice {
    pub id: String,
    pub name: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct MotorStatus {
    pub available: bool,
    pub connected: bool,
    pub device: Option<String>,
    pub device_id: Option<String>,
    pub control_id: Option<String>,
    pub running: bool,
    pub speed_percent: u8,
    pub target_speed_percent: u8,
    pub stopping: bool,
    pub direction: MotorDirection,
    pub command_expires_in_ms: Option<u64>,
    pub error: Option<String>,
}

#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum MotorError {
    #[error("{0}")]
    InvalidConfiguration(&'static str),
    #[error("speed_percent must be in 1..100")]
    InvalidSpeed,
    #[error("This motor supports forward direction only")]
    InvalidDirection,
    #[error("Motor is stopping; wait until it is off before starting again")]
    Stopping,
    #[error("timeout_ms must be in 1..{maximum_ms}")]
    InvalidTimeout { maximum_ms: u64 },
    #[error("Multiple Bluetooth motors match the configured name prefix ({0} devices)")]
    AmbiguousDevices(usize),
    #[error("The selected Bluetooth motor is no longer connected")]
    DeviceChanged,
    #[error("Bluetooth motor control session changed; explicitly start the motor again")]
    ConnectionChanged,
    #[error("Bluetooth motor is disconnected")]
    Disconnected,
    #[error("Bluetooth motor operation failed: {0}")]
    Backend(String),
}

pub trait MotorBackend: Send + 'static {
    fn scan(
        &mut self,
        name_prefix: &str,
        scan_timeout: Duration,
    ) -> impl Future<Output = Result<Vec<MotorDevice>, MotorError>> + Send;

    fn connect(
        &mut self,
        name_prefix: &str,
        device_id: &str,
        scan_timeout: Duration,
    ) -> impl Future<Output = Result<MotorDevice, MotorError>> + Send;

    fn write(&mut self, command: &str) -> impl Future<Output = Result<(), MotorError>> + Send;

    fn disconnect(&mut self) -> impl Future<Output = Result<(), MotorError>> + Send;
}

#[derive(Debug)]
struct Segment {
    seconds: f64,
    acceleration: f64,
}

#[derive(Debug, Default)]
struct MotionProfile {
    position: f64,
    velocity: f64,
    target: u8,
    segments: VecDeque<Segment>,
}

impl MotionProfile {
    fn retarget(&mut self, target: u8) {
        if target == self.target {
            return;
        }
        self.target = target;
        self.segments.clear();
        let mut position = self.position;
        let mut velocity = self.velocity;
        let distance = f64::from(target) - position;
        let stopping_distance = velocity * velocity / (2.0 * MAX_COMMAND_ACCELERATION);
        // A nearby or opposite target cannot instantaneously reverse the ramp.
        if velocity * distance < 0.0 || stopping_distance > distance.abs() {
            self.push_segment(
                velocity.abs() / MAX_COMMAND_ACCELERATION,
                -velocity.signum() * MAX_COMMAND_ACCELERATION,
            );
            position += velocity * velocity.abs() / (2.0 * MAX_COMMAND_ACCELERATION);
            velocity = 0.0;
        }

        let distance = f64::from(target) - position;
        let direction = distance.signum();
        let initial_rate = velocity * direction;
        let peak_rate = (MAX_COMMAND_ACCELERATION * distance.abs()
            + initial_rate * initial_rate / 2.0)
            .sqrt()
            .min(MAX_COMMAND_RATE);
        self.push_segment(
            (peak_rate - initial_rate) / MAX_COMMAND_ACCELERATION,
            direction * MAX_COMMAND_ACCELERATION,
        );
        let cruise_distance = distance.abs()
            - (2.0 * peak_rate * peak_rate - initial_rate * initial_rate)
                / (2.0 * MAX_COMMAND_ACCELERATION);
        if peak_rate > 0.0 {
            self.push_segment(cruise_distance / peak_rate, 0.0);
        }
        self.push_segment(
            peak_rate / MAX_COMMAND_ACCELERATION,
            -direction * MAX_COMMAND_ACCELERATION,
        );
    }

    fn push_segment(&mut self, seconds: f64, acceleration: f64) {
        if seconds > 1e-9 {
            self.segments.push_back(Segment {
                seconds,
                acceleration,
            });
        }
    }

    fn advance(&mut self, mut seconds: f64) {
        while let Some(segment) = self.segments.front_mut() {
            let step = seconds.min(segment.seconds);
            self.position += self.velocity * step + segment.acceleration * step * step / 2.0;
            self.velocity += segment.acceleration * step;
            segment.seconds -= step;
            seconds -= step;
            if segment.seconds <= 1e-9 {
                self.segments.pop_front();
            }
            if seconds <= 1e-9 {
                break;
            }
        }
        if self.segments.is_empty() {
            self.position = f64::from(self.target);
            self.velocity = 0.0;
        }
    }
}

#[derive(Debug)]
struct State {
    connected: bool,
    device: Option<String>,
    device_id: Option<String>,
    control_id: Option<String>,
    running: bool,
    speed_percent: u8,
    direction: MotorDirection,
    expires_at: Option<Instant>,
    error: Option<String>,
    profile: MotionProfile,
    stopping: bool,
    stop_epoch: u64,
    heartbeat_at: Instant,
    profile_at: Instant,
}

impl Default for State {
    fn default() -> Self {
        Self {
            connected: false,
            device: None,
            device_id: None,
            control_id: None,
            running: false,
            speed_percent: 0,
            direction: MotorDirection::Forward,
            expires_at: None,
            error: None,
            profile: MotionProfile::default(),
            stopping: false,
            stop_epoch: 0,
            heartbeat_at: Instant::now(),
            profile_at: Instant::now(),
        }
    }
}

/// Journals motor state changes (`linkhub query <dir> diagnostics --source
/// linkhub.motor`). Lease renewals that do not change speed or direction are
/// not journaled.
struct MotorEvents {
    journal: Option<JournalHandle>,
    sequence: AtomicU64,
}

impl MotorEvents {
    async fn emit(&self, level: DiagnosticLevel, event: &str, message: String, fields: Value) {
        let Value::Object(fields) = fields else {
            unreachable!("motor event fields are objects");
        };
        match level {
            DiagnosticLevel::Error | DiagnosticLevel::Critical => {
                tracing::error!(event, ?fields, "{message}");
            }
            DiagnosticLevel::Warning => tracing::warn!(event, ?fields, "{message}"),
            _ => tracing::info!(event, ?fields, "{message}"),
        }
        let Some(journal) = &self.journal else {
            return;
        };
        let diagnostic = DiagnosticEvent {
            schema_version: 1,
            run_id: journal.run_id(),
            source: "linkhub.motor".to_owned(),
            source_instance: "linkhub.motor".to_owned(),
            source_sequence: self.sequence.fetch_add(1, Ordering::Relaxed) + 1,
            source_wall_time_ns: journal.now_ns(),
            source_monotonic_ns: None,
            sim_time_ns: None,
            sim_time_quality: None,
            level,
            category: "motor".to_owned(),
            event: event.to_owned(),
            message,
            correlation_id: None,
            causation_id: None,
            fields,
            related_records: Vec::new(),
        };
        if let Err(error) = journal.append_diagnostic(diagnostic).await {
            tracing::warn!(%error, "could not journal motor diagnostic");
        }
    }

    async fn stop_requested(&self, reason: &str) {
        self.emit(
            DiagnosticLevel::Info,
            "motor.stop_requested",
            format!("Motor ramping to stop ({reason})"),
            json!({ "reason": reason }),
        )
        .await;
    }
}

struct Inner<B> {
    operation: AsyncMutex<()>,
    backend: AsyncMutex<B>,
    config: MotorConfig,
    state: Mutex<State>,
    supervisor: Mutex<Option<JoinHandle<()>>>,
    events: MotorEvents,
}

pub struct MotorController<B> {
    inner: Arc<Inner<B>>,
}

pub type MotorHandle = Arc<dyn MotorService>;

pub trait MotorService: Send + Sync {
    fn status(&self) -> MotorStatus;

    fn set_running(
        &self,
        device_id: String,
        control_id: String,
        speed_percent: u8,
        direction: MotorDirection,
        timeout_ms: u64,
    ) -> Pin<Box<dyn Future<Output = Result<(), MotorError>> + Send + '_>>;

    fn stop(&self) -> Pin<Box<dyn Future<Output = Result<(), MotorError>> + Send + '_>>;

    fn close(&self) -> Pin<Box<dyn Future<Output = Result<(), MotorError>> + Send + '_>>;
}

impl<B: MotorBackend> MotorController<B> {
    pub fn with_backend(
        backend: B,
        config: MotorConfig,
        journal: Option<JournalHandle>,
    ) -> Result<Self, MotorError> {
        config.validate()?;
        Ok(Self {
            inner: Arc::new(Inner {
                operation: AsyncMutex::new(()),
                backend: AsyncMutex::new(backend),
                config,
                state: Mutex::new(State::default()),
                supervisor: Mutex::new(None),
                events: MotorEvents {
                    journal,
                    sequence: AtomicU64::new(0),
                },
            }),
        })
    }

    #[cfg(test)]
    async fn connect(&self) -> Result<String, MotorError> {
        let _operation = self.inner.operation.lock().await;
        if lock(&self.inner.state).connected {
            self.disconnect().await?;
        }
        let device = self.connect_inner().await?;
        self.start_supervisor();
        Ok(device)
    }

    async fn connect_inner(&self) -> Result<String, MotorError> {
        let result = {
            let mut backend = self.inner.backend.lock().await;
            let connection = async {
                let devices = backend
                    .scan(
                        &self.inner.config.name_prefix,
                        self.inner.config.scan_timeout,
                    )
                    .await?;
                let device = match devices.as_slice() {
                    [device] => device,
                    [] => {
                        return Err(MotorError::Backend(format!(
                            "No Bluetooth motor found for {}",
                            self.inner.config.name_prefix
                        )));
                    }
                    _ => return Err(MotorError::AmbiguousDevices(devices.len())),
                };
                let connected = backend
                    .connect(
                        &self.inner.config.name_prefix,
                        &device.id,
                        self.inner.config.scan_timeout,
                    )
                    .await?;
                backend.write(SAFE_STOP_COMMAND).await?;
                Ok(connected)
            }
            .await;
            match connection {
                Ok(device) => device,
                Err(error) => {
                    if let Err(cleanup_error) = backend.disconnect().await {
                        tracing::error!(%cleanup_error, "Failed to release Bluetooth motor after connection failure");
                    }
                    return self.record_error(error).await;
                }
            }
        };

        {
            let mut state = lock(&self.inner.state);
            state.connected = true;
            state.device = Some(result.name.clone());
            state.device_id = Some(result.id.clone());
            state.control_id = Some(uuid::Uuid::new_v4().to_string());
            state.stop_epoch += 1;
            mark_stopped(&mut state);
            state.error = None;
        }
        self.inner
            .events
            .emit(
                DiagnosticLevel::Info,
                "motor.connected",
                format!("Bluetooth motor {} connected", result.name),
                json!({ "device": result.name, "device_id": result.id }),
            )
            .await;
        Ok(result.name)
    }

    pub fn status(&self) -> MotorStatus {
        let state = lock(&self.inner.state);
        MotorStatus {
            available: true,
            connected: state.connected,
            device: state.device.clone(),
            device_id: state.device_id.clone(),
            control_id: state.control_id.clone(),
            running: state.running,
            speed_percent: state.speed_percent,
            target_speed_percent: state.profile.target,
            stopping: state.stopping,
            direction: state.direction,
            command_expires_in_ms: state.expires_at.map(|expires_at| {
                let millis = expires_at
                    .saturating_duration_since(Instant::now())
                    .as_millis();
                u64::try_from(millis).unwrap_or(u64::MAX)
            }),
            error: state.error.clone(),
        }
    }

    pub async fn set_running(
        &self,
        device_id: &str,
        control_id: &str,
        speed_percent: u8,
        direction: MotorDirection,
        timeout_ms: u64,
    ) -> Result<(), MotorError> {
        let epoch = {
            let state = lock(&self.inner.state);
            if state.stopping {
                return Err(MotorError::Stopping);
            }
            state.stop_epoch
        };
        let _operation = self.inner.operation.lock().await;
        if !(1..=100).contains(&speed_percent) {
            return Err(MotorError::InvalidSpeed);
        }
        if !(1..=self.inner.config.maximum_command_timeout_ms).contains(&timeout_ms) {
            return Err(MotorError::InvalidTimeout {
                maximum_ms: self.inner.config.maximum_command_timeout_ms,
            });
        }
        if direction != MotorDirection::Forward {
            return Err(MotorError::InvalidDirection);
        }
        if lock(&self.inner.state).device_id.as_deref() != Some(device_id) {
            return Err(MotorError::DeviceChanged);
        }
        let changed = {
            let mut state = lock(&self.inner.state);
            if !state.connected {
                return Err(MotorError::Disconnected);
            }
            if state.stop_epoch != epoch || state.stopping {
                return Err(MotorError::Stopping);
            }
            if state.control_id.as_deref() != Some(control_id) {
                return Err(MotorError::ConnectionChanged);
            }
            if state
                .expires_at
                .is_some_and(|expiry| Instant::now() >= expiry)
            {
                Err(begin_stop(&mut state))
            } else {
                let changed = !state.running
                    || state.profile.target != speed_percent
                    || state.direction != direction;
                state.running = true;
                state.profile.retarget(speed_percent);
                state.direction = direction;
                state.expires_at = Some(Instant::now() + Duration::from_millis(timeout_ms));
                state.error = None;
                Ok(changed)
            }
        };
        match changed {
            Err(began) => {
                if began {
                    self.inner.events.stop_requested("command_expired").await;
                }
                Err(MotorError::Stopping)
            }
            Ok(true) => {
                self.inner
                    .events
                    .emit(
                        DiagnosticLevel::Info,
                        "motor.command",
                        format!("Motor commanded to {speed_percent}%"),
                        json!({
                            "device_id": device_id,
                            "speed_percent": speed_percent,
                            "direction": direction,
                            "timeout_ms": timeout_ms,
                        }),
                    )
                    .await;
                Ok(())
            }
            Ok(false) => Ok(()),
        }
    }

    pub async fn stop(&self) -> Result<(), MotorError> {
        let _operation = self.inner.operation.lock().await;
        self.smooth_stop("request").await
    }

    pub async fn close(&self) -> Result<(), MotorError> {
        if !lock(&self.inner.state).connected {
            self.stop_supervisor();
        }
        let _operation = self.inner.operation.lock().await;
        self.disconnect().await
    }

    async fn smooth_stop(&self, reason: &str) -> Result<(), MotorError> {
        if !lock(&self.inner.state).connected {
            return Err(MotorError::Disconnected);
        }
        let began = begin_stop(&mut lock(&self.inner.state));
        if began {
            self.inner.events.stop_requested(reason).await;
        }
        while lock(&self.inner.state).running {
            tokio::time::sleep(PROFILE_INTERVAL).await;
            advance_motor(&self.inner, PROFILE_INTERVAL).await?;
        }
        Ok(())
    }

    async fn disconnect(&self) -> Result<(), MotorError> {
        let (was_connected, device) = {
            let state = lock(&self.inner.state);
            (state.connected, state.device.clone())
        };
        if was_connected {
            self.smooth_stop("disconnect").await?;
        }
        self.stop_supervisor();
        let result = self.inner.backend.lock().await.disconnect().await;
        {
            let mut state = lock(&self.inner.state);
            state.connected = false;
            mark_stopped(&mut state);
            if let Err(error) = &result {
                state.error = Some(error.to_string());
            }
        }
        if was_connected {
            let (level, error) = match &result {
                Ok(()) => (DiagnosticLevel::Info, None),
                Err(error) => (DiagnosticLevel::Warning, Some(error.to_string())),
            };
            self.inner
                .events
                .emit(
                    level,
                    "motor.disconnected",
                    "Bluetooth motor disconnected".to_owned(),
                    json!({ "device": device, "error": error }),
                )
                .await;
        }
        result
    }

    async fn record_error<T>(&self, error: MotorError) -> Result<T, MotorError> {
        record_motor_error(&self.inner, &error).await;
        Err(error)
    }

    fn start_supervisor(&self) {
        let weak = Arc::downgrade(&self.inner);
        let interval = self.inner.config.heartbeat_interval;
        *lock(&self.inner.supervisor) = Some(tokio::spawn(supervise(weak, interval)));
    }

    fn stop_supervisor(&self) {
        if let Some(task) = lock(&self.inner.supervisor).take() {
            task.abort();
        }
    }
}

impl<B: MotorBackend> MotorService for MotorController<B> {
    fn status(&self) -> MotorStatus {
        MotorController::status(self)
    }

    fn set_running(
        &self,
        device_id: String,
        control_id: String,
        speed_percent: u8,
        direction: MotorDirection,
        timeout_ms: u64,
    ) -> Pin<Box<dyn Future<Output = Result<(), MotorError>> + Send + '_>> {
        Box::pin(async move {
            MotorController::set_running(
                self,
                &device_id,
                &control_id,
                speed_percent,
                direction,
                timeout_ms,
            )
            .await
        })
    }

    fn stop(&self) -> Pin<Box<dyn Future<Output = Result<(), MotorError>> + Send + '_>> {
        Box::pin(MotorController::stop(self))
    }

    fn close(&self) -> Pin<Box<dyn Future<Output = Result<(), MotorError>> + Send + '_>> {
        Box::pin(MotorController::close(self))
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn mark_stopped(state: &mut State) {
    state.running = false;
    state.speed_percent = 0;
    state.expires_at = None;
    state.profile = MotionProfile::default();
    state.stopping = false;
}

/// Returns whether this call started ramping a running motor down.
fn begin_stop(state: &mut State) -> bool {
    let began = state.running && !state.stopping;
    if !state.stopping {
        state.stop_epoch += 1;
        state.control_id = Some(uuid::Uuid::new_v4().to_string());
        state.stopping = true;
        state.expires_at = None;
        state.profile.retarget(0);
    }
    if !state.running {
        state.stopping = false;
    }
    began
}

async fn record_motor_error<B>(inner: &Inner<B>, error: &MotorError) {
    {
        let mut state = lock(&inner.state);
        state.connected = false;
        state.expires_at = None;
        state.error = Some(error.to_string());
    }
    inner
        .events
        .emit(
            DiagnosticLevel::Error,
            "motor.error",
            format!("Bluetooth motor state is unconfirmed: {error}"),
            json!({ "error": error.to_string() }),
        )
        .await;
}

async fn advance_motor<B: MotorBackend>(
    inner: &Inner<B>,
    step: Duration,
) -> Result<(), MotorError> {
    let (command, finished, expired) = {
        let mut state = lock(&inner.state);
        if !state.connected {
            return Err(MotorError::Disconnected);
        }
        let expired = state
            .expires_at
            .is_some_and(|expiry| Instant::now() >= expiry)
            && begin_stop(&mut state);
        if !state.running {
            (None, false, expired)
        } else {
            // Never catch up after a stalled task/link with a large command jump.
            let now = Instant::now();
            let elapsed = now.saturating_duration_since(state.profile_at).min(step);
            state.profile_at = now;
            state.profile.advance(elapsed.as_secs_f64());
            let finished = state.stopping && state.profile.segments.is_empty();
            let speed = state.profile.position.round().clamp(0.0, 100.0) as u8;
            let command = if finished {
                Some(SAFE_STOP_COMMAND.to_owned())
            } else if speed != state.speed_percent {
                Some(format!(
                    "D:{};B:0;S:{speed};E:1\n",
                    state.direction.wire_value()
                ))
            } else {
                None
            };
            state.speed_percent = speed;
            (command, finished, expired)
        }
    };
    if expired {
        inner.events.stop_requested("command_expired").await;
    }
    let result = async {
        let mut backend = inner.backend.lock().await;
        if let Some(command) = command {
            backend.write(&command).await?;
        }
        if Instant::now() >= lock(&inner.state).heartbeat_at {
            backend.write("H\n").await?;
            lock(&inner.state).heartbeat_at = Instant::now() + inner.config.heartbeat_interval;
        }
        Ok::<_, MotorError>(())
    }
    .await;
    if let Err(error) = result {
        record_motor_error(inner, &error).await;
        if let Err(cleanup_error) = inner.backend.lock().await.disconnect().await {
            tracing::error!(%cleanup_error, "Failed to release disconnected Bluetooth motor");
        }
        return Err(error);
    }
    if finished {
        mark_stopped(&mut lock(&inner.state));
        inner
            .events
            .emit(
                DiagnosticLevel::Info,
                "motor.stopped",
                "Motor stopped".to_owned(),
                json!({}),
            )
            .await;
    }
    Ok(())
}

async fn supervise<B: MotorBackend>(weak: Weak<Inner<B>>, interval: Duration) {
    let step = PROFILE_INTERVAL.min(interval);
    let mut delay = Duration::ZERO;
    loop {
        tokio::time::sleep(delay).await;
        let Some(inner) = weak.upgrade() else {
            return;
        };
        let _operation = inner.operation.lock().await;

        if lock(&inner.state).connected {
            delay = if advance_motor(&inner, step).await.is_ok() {
                step
            } else {
                RECONNECT_INTERVAL
            };
        } else {
            let motor = MotorController {
                inner: Arc::clone(&inner),
            };
            delay = match motor.connect_inner().await {
                Ok(_) => step,
                Err(error) => {
                    tracing::warn!(%error, "Bluetooth motor auto-connect failed; retrying");
                    RECONNECT_INTERVAL
                }
            };
        }
    }
}

mod bluetooth {
    use super::{MotorBackend, MotorDevice, MotorError, NUS_RX_UUID, NUS_SERVICE_UUID};
    use btleplug::api::{Central, Manager as _, Peripheral as _, ScanFilter, WriteType};
    use btleplug::platform::{Adapter, Manager, Peripheral};
    use std::time::Duration;
    use uuid::Uuid;

    pub struct BtleplugBackend {
        adapter: Option<Adapter>,
        peripheral: Option<Peripheral>,
    }

    impl BtleplugBackend {
        pub async fn new() -> Result<Self, MotorError> {
            Ok(Self {
                adapter: None,
                peripheral: None,
            })
        }

        async fn adapter(&mut self) -> Result<&Adapter, MotorError> {
            if self.adapter.is_none() {
                let manager = Manager::new().await.map_err(backend_error)?;
                let adapter = manager
                    .adapters()
                    .await
                    .map_err(backend_error)?
                    .into_iter()
                    .next()
                    .ok_or_else(|| MotorError::Backend("no Bluetooth adapter found".to_owned()))?;
                self.adapter = Some(adapter);
            }
            self.adapter
                .as_ref()
                .ok_or_else(|| MotorError::Backend("no Bluetooth adapter found".to_owned()))
        }

        async fn devices(
            &mut self,
            name_prefix: &str,
        ) -> Result<Vec<(Peripheral, MotorDevice)>, MotorError> {
            let mut devices = Vec::new();
            for peripheral in self
                .adapter()
                .await?
                .peripherals()
                .await
                .map_err(backend_error)?
            {
                let properties = peripheral.properties().await.map_err(backend_error)?;
                if let Some(name) = properties.and_then(|value| value.local_name)
                    && name.starts_with(name_prefix)
                {
                    let id = peripheral.id().to_string();
                    devices.push((peripheral, MotorDevice { id, name }));
                }
            }
            devices.sort_by(|a, b| a.1.id.cmp(&b.1.id));
            Ok(devices)
        }
    }

    impl MotorBackend for BtleplugBackend {
        async fn scan(
            &mut self,
            name_prefix: &str,
            scan_timeout: Duration,
        ) -> Result<Vec<MotorDevice>, MotorError> {
            self.adapter()
                .await?
                .start_scan(ScanFilter::default())
                .await
                .map_err(backend_error)?;
            tokio::time::sleep(scan_timeout).await;
            let result = self.devices(name_prefix).await;
            self.adapter()
                .await?
                .stop_scan()
                .await
                .map_err(backend_error)?;
            Ok(result?.into_iter().map(|(_, device)| device).collect())
        }

        async fn connect(
            &mut self,
            name_prefix: &str,
            device_id: &str,
            scan_timeout: Duration,
        ) -> Result<MotorDevice, MotorError> {
            self.adapter()
                .await?
                .start_scan(ScanFilter::default())
                .await
                .map_err(backend_error)?;
            let deadline = tokio::time::Instant::now() + scan_timeout;
            let result = async {
                loop {
                    for (peripheral, device) in self.devices(name_prefix).await? {
                        if device_id == device.id {
                            return Ok((peripheral, device));
                        }
                    }
                    if tokio::time::Instant::now() >= deadline {
                        return Err(MotorError::Backend(format!(
                            "No Bluetooth motor found for {}",
                            device_id
                        )));
                    }
                    tokio::time::sleep(Duration::from_millis(100)).await;
                }
            }
            .await;
            self.adapter()
                .await?
                .stop_scan()
                .await
                .map_err(backend_error)?;
            let found = result?;

            self.peripheral = Some(found.0);
            let peripheral = self.peripheral.as_ref().ok_or(MotorError::Disconnected)?;
            peripheral.connect().await.map_err(backend_error)?;
            peripheral
                .discover_services()
                .await
                .map_err(backend_error)?;
            let service_uuid = Uuid::parse_str(NUS_SERVICE_UUID)
                .map_err(|error| MotorError::Backend(error.to_string()))?;
            if !peripheral
                .services()
                .iter()
                .any(|service| service.uuid == service_uuid)
            {
                return Err(MotorError::Backend(format!(
                    "{} does not expose the Nordic UART service",
                    found.1.name
                )));
            }
            Ok(found.1)
        }

        async fn write(&mut self, command: &str) -> Result<(), MotorError> {
            let peripheral = self.peripheral.as_ref().ok_or(MotorError::Disconnected)?;
            if !peripheral.is_connected().await.map_err(backend_error)? {
                return Err(MotorError::Disconnected);
            }
            let rx_uuid = Uuid::parse_str(NUS_RX_UUID)
                .map_err(|error| MotorError::Backend(error.to_string()))?;
            let characteristic = peripheral
                .characteristics()
                .into_iter()
                .find(|characteristic| characteristic.uuid == rx_uuid)
                .ok_or_else(|| {
                    MotorError::Backend("Nordic UART RX characteristic is missing".to_owned())
                })?;
            peripheral
                .write(
                    &characteristic,
                    command.as_bytes(),
                    WriteType::WithoutResponse,
                )
                .await
                .map_err(backend_error)
        }

        async fn disconnect(&mut self) -> Result<(), MotorError> {
            if let Some(adapter) = self.adapter.take()
                && let Err(error) = adapter.stop_scan().await
            {
                tracing::warn!(%error, "Failed to stop Bluetooth motor discovery during cleanup");
            }
            let Some(peripheral) = self.peripheral.take() else {
                return Ok(());
            };
            if peripheral.is_connected().await.map_err(backend_error)? {
                peripheral.disconnect().await.map_err(backend_error)?;
            }
            Ok(())
        }
    }

    fn backend_error(error: impl std::fmt::Display) -> MotorError {
        MotorError::Backend(error.to_string())
    }
}

pub use bluetooth::BtleplugBackend;

pub type BleMotorController = MotorController<BtleplugBackend>;

impl MotorController<BtleplugBackend> {
    pub async fn bluetooth(
        config: MotorConfig,
        journal: JournalHandle,
    ) -> Result<Self, MotorError> {
        let controller = Self::with_backend(BtleplugBackend::new().await?, config, Some(journal))?;
        controller.start_supervisor();
        Ok(controller)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::{
        Router,
        body::{Body, to_bytes},
        http::{Request, StatusCode},
    };
    use serde_json::{Value, json};
    use tower::ServiceExt;

    #[derive(Clone, Default)]
    struct MockBackend {
        calls: Arc<Mutex<Vec<String>>>,
        fail_writes: Arc<Mutex<bool>>,
        fail_scan: Arc<Mutex<bool>>,
        devices: Arc<Mutex<Option<Vec<MotorDevice>>>>,
        scan_delay: Duration,
    }

    impl MotorBackend for MockBackend {
        async fn scan(
            &mut self,
            name_prefix: &str,
            _scan_timeout: Duration,
        ) -> Result<Vec<MotorDevice>, MotorError> {
            lock(&self.calls).push("scan".to_owned());
            if !self.scan_delay.is_zero() {
                tokio::time::sleep(self.scan_delay).await;
            }
            if *lock(&self.fail_scan) {
                return Err(MotorError::Backend("mock adapter unavailable".to_owned()));
            }
            if let Some(devices) = &*lock(&self.devices) {
                return Ok(devices.clone());
            }
            Ok(vec![MotorDevice {
                id: "motor-1".to_owned(),
                name: format!("{name_prefix}-mock"),
            }])
        }

        async fn connect(
            &mut self,
            name_prefix: &str,
            device_id: &str,
            _scan_timeout: Duration,
        ) -> Result<MotorDevice, MotorError> {
            lock(&self.calls).push(format!("connect:{device_id}"));
            Ok(MotorDevice {
                id: device_id.to_owned(),
                name: format!("{name_prefix}-mock"),
            })
        }

        async fn write(&mut self, command: &str) -> Result<(), MotorError> {
            lock(&self.calls).push(command.to_owned());
            if *lock(&self.fail_writes) {
                return Err(MotorError::Backend("mock write failure".to_owned()));
            }
            Ok(())
        }

        async fn disconnect(&mut self) -> Result<(), MotorError> {
            lock(&self.calls).push("disconnect".to_owned());
            Ok(())
        }
    }

    fn test_controller(
        heartbeat_interval: Duration,
        maximum_command_timeout_ms: u64,
    ) -> (MotorController<MockBackend>, Arc<Mutex<Vec<String>>>) {
        let backend = MockBackend::default();
        let calls = Arc::clone(&backend.calls);
        let config = MotorConfig {
            heartbeat_interval,
            maximum_command_timeout_ms,
            ..MotorConfig::default()
        };
        (
            MotorController::with_backend(backend, config, None).unwrap(),
            calls,
        )
    }

    async fn elapse(milliseconds: u64) {
        tokio::task::yield_now().await;
        for _ in 0..milliseconds / 20 {
            tokio::time::advance(PROFILE_INTERVAL).await;
            tokio::task::yield_now().await;
        }
    }

    fn connection(motor: &MotorController<MockBackend>) -> String {
        motor.status().control_id.unwrap_or_default()
    }

    fn check_profile_step(profile: &mut MotionProfile) {
        let position = profile.position;
        let velocity = profile.velocity;
        profile.advance(0.02);
        assert!(
            (-1e-8..=100.0 + 1e-8).contains(&profile.position),
            "{profile:?}"
        );
        assert!(profile.velocity.abs() <= MAX_COMMAND_RATE + 1e-8);
        assert!((profile.velocity - velocity).abs() <= MAX_COMMAND_ACCELERATION * 0.02 + 1e-8);
        assert!((profile.position - position).abs() <= MAX_COMMAND_RATE * 0.02 + 1e-8);
    }

    #[test]
    fn full_scale_profile_takes_five_seconds_in_both_directions() {
        let mut profile = MotionProfile::default();
        for target in [100, 0] {
            profile.retarget(target);
            for _ in 0..249 {
                check_profile_step(&mut profile);
                assert!(!profile.segments.is_empty());
            }

            check_profile_step(&mut profile);
            assert!(profile.segments.is_empty());
            assert_eq!(profile.position, f64::from(target));
            assert_eq!(profile.velocity, 0.0);
        }
    }

    #[tokio::test(start_paused = true)]
    async fn link_loss_reconnects_off_and_rejects_the_previous_connections_commands() {
        let backend = MockBackend::default();
        let fail_writes = Arc::clone(&backend.fail_writes);
        let calls = Arc::clone(&backend.calls);
        let motor = MotorController::with_backend(backend, MotorConfig::default(), None).unwrap();
        motor.connect().await.unwrap();
        let old_connection = connection(&motor);
        motor
            .set_running(
                "motor-1",
                &old_connection,
                50,
                MotorDirection::Forward,
                2_000,
            )
            .await
            .unwrap();
        *lock(&fail_writes) = true;
        elapse(500).await;
        let disconnected = motor.status();
        assert!(!disconnected.connected);
        assert!(disconnected.running);
        assert!(disconnected.error.is_some());
        assert_eq!(lock(&calls).last().unwrap(), "disconnect");
        let released_calls = lock(&calls).len();
        elapse(1_000).await;
        assert_eq!(lock(&calls).len(), released_calls);
        assert_eq!(motor.status(), disconnected);
        *lock(&fail_writes) = false;
        elapse(1_100).await;
        assert!(motor.status().connected);
        assert!(!motor.status().running);
        assert!(motor.status().error.is_none());
        assert_ne!(connection(&motor), old_connection);
        assert_eq!(
            motor
                .set_running(
                    "motor-1",
                    &old_connection,
                    50,
                    MotorDirection::Forward,
                    2_000
                )
                .await,
            Err(MotorError::ConnectionChanged)
        );
        elapse(500).await;
        assert!(!motor.status().running);
        motor.close().await.unwrap();
    }

    #[test]
    fn arbitrary_retargeting_preserves_command_and_rate_limits() {
        let mut profile = MotionProfile::default();
        let mut random = 17_u32;
        for _ in 0..5_000 {
            random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let position = profile.position;
            let velocity = profile.velocity;
            profile.retarget((random % 101) as u8);
            assert_eq!(profile.position, position);
            assert_eq!(profile.velocity, velocity);
            for _ in 0..7 {
                check_profile_step(&mut profile);
            }
        }
        profile.retarget(0);
        for _ in 0..350 {
            check_profile_step(&mut profile);
        }
        assert_eq!(profile.position, 0.0);
        assert!(profile.segments.is_empty());
    }

    #[test]
    fn renewing_the_same_target_does_not_restart_the_profile() {
        let mut profile = MotionProfile::default();
        profile.retarget(100);
        for _ in 0..250 {
            profile.retarget(100);
            check_profile_step(&mut profile);
        }
        assert_eq!(profile.position, 100.0);
        assert!(profile.segments.is_empty());
    }

    #[tokio::test(start_paused = true)]
    async fn run_targets_are_applied_gradually_and_renewals_preserve_progress() {
        let (motor, calls) = test_controller(Duration::from_millis(500), 10_000);
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                2_000,
            )
            .await
            .unwrap();
        assert_eq!(motor.status().speed_percent, 0);
        assert_eq!(motor.status().target_speed_percent, 100);
        assert!(!lock(&calls).iter().any(|call| call.starts_with("D:")));
        for _ in 0..10 {
            elapse(500).await;
            motor
                .set_running(
                    "motor-1",
                    &connection(&motor),
                    100,
                    MotorDirection::Forward,
                    2_000,
                )
                .await
                .unwrap();
        }
        assert_eq!(motor.status().speed_percent, 100);
        {
            let calls = lock(&calls);
            let speeds: Vec<u8> = calls
                .iter()
                .filter_map(|call| {
                    call.strip_prefix("D:F;B:0;S:")?
                        .strip_suffix(";E:1\n")?
                        .parse()
                        .ok()
                })
                .collect();
            assert_eq!(speeds, (1..=100).collect::<Vec<_>>());
        }
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn expired_lease_cannot_be_renewed_before_supervisor_notices_it() {
        let (motor, _) = test_controller(Duration::from_millis(500), 10_000);
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                20,
            )
            .await
            .unwrap();
        // The supervisor has not been scheduled yet.
        tokio::time::advance(Duration::from_millis(40)).await;
        assert_eq!(
            motor
                .set_running(
                    "motor-1",
                    &connection(&motor),
                    100,
                    MotorDirection::Forward,
                    2_000
                )
                .await,
            Err(MotorError::Stopping)
        );
        assert_eq!(motor.status().target_speed_percent, 0);
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn command_expiry_ramps_down_before_safe_stop() {
        let (motor, calls) = test_controller(Duration::from_millis(500), 10_000);
        assert_eq!(motor.connect().await.unwrap(), "BLDC-mock");
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                1_200,
            )
            .await
            .unwrap();
        elapse(1_180).await;
        assert!(motor.status().running);
        assert!(motor.status().speed_percent > 0);
        elapse(40).await;
        assert!(motor.status().stopping);
        assert_eq!(motor.status().target_speed_percent, 0);
        assert!(motor.status().running);
        assert_eq!(
            lock(&calls)
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count(),
            1
        );
        assert_eq!(
            motor
                .set_running(
                    "motor-1",
                    &connection(&motor),
                    100,
                    MotorDirection::Forward,
                    2_000
                )
                .await,
            Err(MotorError::Stopping)
        );
        elapse(6_000).await;
        assert!(
            lock(&calls)
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count()
                >= 2
        );
        assert!(!motor.status().running);
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn cancelled_stop_is_completed_by_the_supervisor() {
        let (motor, calls) = test_controller(Duration::from_millis(500), 10_000);
        let motor = Arc::new(motor);
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        elapse(5_000).await;
        assert_eq!(motor.status().speed_percent, 100);
        let stopping = {
            let motor = motor.clone();
            tokio::spawn(async move { motor.stop().await })
        };
        tokio::task::yield_now().await;
        assert!(motor.status().stopping);
        stopping.abort();
        assert!(stopping.await.unwrap_err().is_cancelled());
        elapse(1_000).await;
        assert!(motor.status().running);
        assert!(motor.status().speed_percent < 100);
        assert_eq!(
            lock(&calls)
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count(),
            1
        );
        elapse(4_200).await;
        assert!(!motor.status().running);
        assert_eq!(motor.status().speed_percent, 0);
        assert_eq!(
            lock(&calls)
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count(),
            2
        );
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn explicit_stop_keeps_heartbeats_and_ramps_before_disabling_without_braking() {
        let (motor, calls) = test_controller(Duration::from_millis(500), 10_000);
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        elapse(5_000).await;
        let before = lock(&calls).len();
        let started = Instant::now();
        motor.stop().await.unwrap();
        assert!(started.elapsed() >= Duration::from_secs(5));
        let calls = lock(&calls);
        assert_eq!(
            calls.iter().filter(|call| *call == "S:0;E:0;B:0\n").count(),
            2
        );
        assert!(calls.iter().all(|call| !call.contains("B:1")));
        let stopping = &calls[before..];
        assert!(stopping.iter().filter(|call| *call == "H\n").count() >= 9);
        let speeds: Vec<u8> = stopping
            .iter()
            .filter_map(|call| {
                call.strip_prefix("D:F;B:0;S:")?
                    .strip_suffix(";E:1\n")?
                    .parse()
                    .ok()
            })
            .collect();
        assert_eq!(speeds.first(), Some(&99));
        assert_eq!(speeds.last(), Some(&0));
        assert!(speeds.windows(2).all(|pair| pair[0] - pair[1] == 1));
        assert_eq!(
            stopping
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count(),
            1
        );
    }

    #[tokio::test(start_paused = true)]
    async fn delayed_supervisor_does_not_catch_up_with_a_large_jump() {
        let (motor, _) = test_controller(Duration::from_millis(500), 10_000);
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        elapse(1_000).await;
        let operation = motor.inner.operation.lock().await;
        let before = motor.status().speed_percent;
        tokio::time::advance(Duration::from_secs(2)).await;
        tokio::task::yield_now().await;
        drop(operation);
        tokio::task::yield_now().await;
        assert!(motor.status().speed_percent <= before + 1);
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn failed_ramp_write_reports_uncertainty_without_abrupt_brake() {
        let backend = MockBackend::default();
        let failures = backend.fail_writes.clone();
        let calls = backend.calls.clone();
        let motor = MotorController::with_backend(backend, MotorConfig::default(), None).unwrap();
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                100,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        elapse(5_000).await;
        *lock(&failures) = true;
        assert!(motor.stop().await.is_err());
        assert!(!motor.status().connected);
        assert!(motor.status().running);
        assert!(motor.status().error.unwrap().contains("mock write failure"));
        assert_eq!(
            lock(&calls)
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count(),
            1
        );
    }

    #[tokio::test]
    async fn validates_commands_before_touching_backend() {
        let (motor, calls) = test_controller(Duration::from_secs(1), 10_000);

        assert_eq!(
            motor
                .set_running("motor-1", "", 10, MotorDirection::Reverse, 1_000)
                .await,
            Err(MotorError::InvalidDirection)
        );
        assert_eq!(
            motor
                .set_running("motor-1", "", 0, MotorDirection::Forward, 1_000)
                .await,
            Err(MotorError::InvalidSpeed)
        );
        assert_eq!(
            motor
                .set_running("motor-1", "", 101, MotorDirection::Forward, 1_000)
                .await,
            Err(MotorError::InvalidSpeed)
        );
        assert_eq!(
            motor
                .set_running("motor-1", "", 10, MotorDirection::Forward, 0)
                .await,
            Err(MotorError::InvalidTimeout { maximum_ms: 10_000 })
        );
        assert_eq!(
            motor
                .set_running("motor-1", "", 10, MotorDirection::Forward, 10_001)
                .await,
            Err(MotorError::InvalidTimeout { maximum_ms: 10_000 })
        );
        assert!(lock(&calls).is_empty());
    }

    #[tokio::test(start_paused = true)]
    async fn stop_and_reconnect_are_safe() {
        let (motor, calls) = test_controller(Duration::from_secs(1), 10_000);
        motor.connect().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                25,
                MotorDirection::Forward,
                1_000,
            )
            .await
            .unwrap();
        assert_eq!(
            motor.status(),
            MotorStatus {
                available: true,
                connected: true,
                device: Some("BLDC-mock".to_owned()),
                device_id: Some("motor-1".to_owned()),
                control_id: motor.status().control_id,
                running: true,
                speed_percent: 0,
                target_speed_percent: 25,
                stopping: false,
                direction: MotorDirection::Forward,
                command_expires_in_ms: motor.status().command_expires_in_ms,
                error: None,
            }
        );

        motor.stop().await.unwrap();
        assert!(!motor.status().running);
        assert_eq!(motor.connect().await.unwrap(), "BLDC-mock");

        let calls = lock(&calls);
        assert_eq!(
            calls
                .iter()
                .filter(|call| *call == "connect:motor-1")
                .count(),
            2
        );
        assert!(
            calls
                .iter()
                .filter(|call| *call == SAFE_STOP_COMMAND)
                .count()
                >= 3
        );
        assert_eq!(calls.iter().filter(|call| *call == "disconnect").count(), 1);
    }

    #[tokio::test(start_paused = true)]
    async fn auto_connection_retries_missing_adapter_and_rejects_zero_or_multiple_matches() {
        let backend = MockBackend::default();
        let fail_scan = backend.fail_scan.clone();
        let devices = backend.devices.clone();
        let calls = backend.calls.clone();
        *lock(&fail_scan) = true;
        let motor = MotorController::with_backend(backend, MotorConfig::default(), None).unwrap();
        motor.start_supervisor();
        elapse(20).await;
        assert!(
            motor
                .status()
                .error
                .unwrap()
                .contains("adapter unavailable")
        );
        *lock(&fail_scan) = false;
        *lock(&devices) = Some(vec![]);
        elapse(2_000).await;
        assert!(motor.status().error.unwrap().contains("No Bluetooth motor"));
        *lock(&devices) = Some(vec![
            MotorDevice {
                id: "motor-1".into(),
                name: "BLDC A".into(),
            },
            MotorDevice {
                id: "motor-2".into(),
                name: "BLDC B".into(),
            },
        ]);
        elapse(2_000).await;
        assert!(
            motor
                .status()
                .error
                .unwrap()
                .contains("Multiple Bluetooth motors")
        );
        assert!(!lock(&calls).iter().any(|call| call.starts_with("connect:")));
        lock(&devices).as_mut().unwrap().pop();
        elapse(2_000).await;
        assert!(motor.status().connected);
        assert!(!motor.status().running);
        assert!(motor.status().error.is_none());
        assert!(lock(&calls).iter().any(|call| call == SAFE_STOP_COMMAND));
        assert!(!lock(&calls).iter().any(|call| call.contains("E:1")));
        let scans = lock(&calls).iter().filter(|call| *call == "scan").count();
        elapse(3_000).await;
        assert_eq!(
            lock(&calls).iter().filter(|call| *call == "scan").count(),
            scans
        );
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn reconnect_and_close_wait_for_the_same_ramp() {
        let (motor, calls) = test_controller(Duration::from_millis(500), 10_000);
        motor.connect().await.unwrap();
        for reconnect in [true, false] {
            motor
                .set_running(
                    "motor-1",
                    &connection(&motor),
                    100,
                    MotorDirection::Forward,
                    10_000,
                )
                .await
                .unwrap();
            elapse(5_000).await;
            let started = Instant::now();
            if reconnect {
                motor.connect().await.unwrap();
            } else {
                motor.close().await.unwrap();
            }
            assert!(started.elapsed() >= Duration::from_secs(5));
            assert!(!motor.status().running);
            assert_eq!(motor.status().connected, reconnect);
        }
        let calls: Vec<_> = lock(&calls)
            .iter()
            .filter(|call| *call != "H\n")
            .cloned()
            .collect();
        for (index, call) in calls.iter().enumerate() {
            if call == "disconnect" {
                assert_eq!(calls[index - 1], "S:0;E:0;B:0\n");
                assert_eq!(calls[index - 2], "D:F;B:0;S:0;E:1\n");
            }
        }
        assert!(calls.iter().all(|call| !call.contains("B:1")));
    }

    #[tokio::test(start_paused = true)]
    async fn a_run_queued_before_stop_cannot_restart_the_motor_afterwards() {
        let (motor, _) = test_controller(Duration::from_millis(500), 10_000);
        let motor = Arc::new(motor);
        motor.connect().await.unwrap();
        let operation = motor.inner.operation.lock().await;
        let pending = {
            let motor = motor.clone();
            tokio::spawn(async move {
                motor
                    .set_running(
                        "motor-1",
                        &connection(&motor),
                        100,
                        MotorDirection::Forward,
                        10_000,
                    )
                    .await
            })
        };
        tokio::task::yield_now().await;
        begin_stop(&mut lock(&motor.inner.state));
        drop(operation);
        assert_eq!(pending.await.unwrap(), Err(MotorError::Stopping));
        assert!(!motor.status().running);
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn stopped_or_expired_control_sessions_cannot_restart_the_motor() {
        let (motor, _) = test_controller(Duration::from_millis(500), 10_000);
        motor.connect().await.unwrap();
        for expire in [false, true] {
            let control = connection(&motor);
            motor
                .set_running("motor-1", &control, 30, MotorDirection::Forward, 2_000)
                .await
                .unwrap();
            elapse(500).await;
            if expire {
                elapse(5_000).await;
            } else {
                motor.stop().await.unwrap();
            }
            assert!(!motor.status().running);
            assert_eq!(motor.status().speed_percent, 0);
            assert_ne!(connection(&motor), control);
            assert_eq!(
                motor
                    .set_running("motor-1", &control, 30, MotorDirection::Forward, 2_000)
                    .await,
                Err(MotorError::ConnectionChanged)
            );
            elapse(2_000).await;
            assert!(!motor.status().running);
        }
        motor.close().await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn close_cancels_pending_discovery_without_reconnecting() {
        let backend = MockBackend {
            scan_delay: Duration::from_secs(60),
            ..MockBackend::default()
        };
        let calls = backend.calls.clone();
        let motor = MotorController::with_backend(backend, MotorConfig::default(), None).unwrap();
        motor.start_supervisor();
        elapse(20).await;
        assert_eq!(&*lock(&calls), &["scan"]);
        motor.close().await.unwrap();
        let stopped_calls = lock(&calls).clone();
        elapse(3_000).await;
        assert_eq!(*lock(&calls), stopped_calls);
        assert!(!motor.status().connected);
    }

    #[tokio::test]
    async fn stale_commands_cannot_power_a_different_device() {
        let (motor, calls) = test_controller(Duration::from_secs(1), 10_000);
        motor.connect().await.unwrap();
        let before = lock(&calls).len();
        assert_eq!(
            motor
                .set_running(
                    "motor-2",
                    &connection(&motor),
                    25,
                    MotorDirection::Forward,
                    2_000
                )
                .await,
            Err(MotorError::DeviceChanged)
        );
        assert_eq!(lock(&calls).len(), before);
        assert!(!motor.status().running);
    }

    #[tokio::test(start_paused = true)]
    async fn journals_state_changes_but_not_lease_renewals() {
        let directory = tempfile::TempDir::new().unwrap();
        let (journal, task) = crate::journal::JournalHandle::start(
            crate::journal::JournalConfig::for_directory(directory.path(), uuid::Uuid::new_v4()),
        )
        .await
        .unwrap();
        let backend = MockBackend::default();
        let failures = backend.fail_writes.clone();
        let motor =
            MotorController::with_backend(backend, MotorConfig::default(), Some(journal.clone()))
                .unwrap();
        motor.connect().await.unwrap();
        for speed in [20, 20, 20, 40] {
            motor
                .set_running(
                    "motor-1",
                    &connection(&motor),
                    speed,
                    MotorDirection::Forward,
                    1_000,
                )
                .await
                .unwrap();
        }
        elapse(4_000).await;
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                30,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        motor.stop().await.unwrap();
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                30,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        motor.close().await.unwrap();
        motor.connect().await.unwrap();
        *lock(&failures) = true;
        motor
            .set_running(
                "motor-1",
                &connection(&motor),
                30,
                MotorDirection::Forward,
                10_000,
            )
            .await
            .unwrap();
        elapse(600).await;

        let events: Vec<_> = journal
            .records_after(0)
            .await
            .unwrap()
            .into_iter()
            .filter_map(|record| match record.payload {
                crate::records::RecordPayload::Diagnostic(event) => Some(event),
                _ => None,
            })
            .collect();
        let names: Vec<_> = events.iter().map(|event| event.event.as_str()).collect();
        assert_eq!(
            names,
            [
                "motor.connected",
                "motor.command",
                "motor.command",
                "motor.stop_requested",
                "motor.stopped",
                "motor.command",
                "motor.stop_requested",
                "motor.stopped",
                "motor.command",
                "motor.stop_requested",
                "motor.stopped",
                "motor.disconnected",
                "motor.connected",
                "motor.command",
                "motor.error",
            ]
        );
        let reasons: Vec<_> = events
            .iter()
            .filter(|event| event.event == "motor.stop_requested")
            .map(|event| event.fields["reason"].as_str().unwrap())
            .collect();
        assert_eq!(reasons, ["command_expired", "request", "disconnect"]);
        assert_eq!(events[2].fields["speed_percent"], 40);
        assert_eq!(events[2].fields["direction"], "forward");
        assert_eq!(events[14].level, DiagnosticLevel::Error);
        assert!(events.iter().all(|event| event.source == "linkhub.motor"));
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }

    async fn call(app: &Router, method: &str, path: &str, body: Value) -> (StatusCode, Value) {
        let response = app
            .clone()
            .oneshot(
                Request::builder()
                    .method(method)
                    .uri(path)
                    .header("content-type", "application/json")
                    .body(Body::from(body.to_string()))
                    .unwrap(),
            )
            .await
            .unwrap();
        let status = response.status();
        let bytes = to_bytes(response.into_body(), usize::MAX).await.unwrap();
        (status, serde_json::from_slice(&bytes).unwrap())
    }

    #[tokio::test]
    async fn http_motor_experiment_interlock() {
        let directory = tempfile::TempDir::new().unwrap();
        let (journal, task) = crate::journal::JournalHandle::start(
            crate::journal::JournalConfig::for_directory(directory.path(), uuid::Uuid::new_v4()),
        )
        .await
        .unwrap();
        let (motor, writes) = test_controller(Duration::from_secs(1), 10_000);
        let motor = Arc::new(motor);
        let unconfigured =
            crate::http::router_with_motor(journal.clone(), None, Some(motor.clone()));
        let app = crate::http::router_with_motor_and_static(
            journal.clone(),
            None,
            Some(motor.clone()),
            Some(crate::experiment::ExperimentConfig {
                directory: directory.path().join("experiments"),
                time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
                camera: None,
                gopro: None,
            }),
            None,
            false,
            None,
        );

        motor.start_supervisor();
        tokio::time::timeout(Duration::from_secs(1), async {
            while !motor.status().connected {
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
        let control_id = connection(&motor);
        let (code, status) = call(&app, "GET", "/v1/motor", json!({})).await;
        assert_eq!(code, StatusCode::OK);
        assert_eq!(status["connected"], true);
        assert_eq!(status["running"], false);
        assert_eq!(status["device_id"], "motor-1");

        let command = json!({
            "experiment_id": uuid::Uuid::new_v4(),
            "device_id": "motor-1", "control_id": control_id, "speed_percent": 10,
            "direction": "forward", "timeout_ms": 2000
        });
        assert_eq!(
            call(&unconfigured, "PUT", "/v1/motor", command.clone())
                .await
                .0,
            StatusCode::NOT_FOUND
        );
        let (code, error) = call(&app, "PUT", "/v1/motor", command.clone()).await;
        assert_eq!(code, StatusCode::CONFLICT);
        assert_eq!(error["error"], "experiment_not_running");
        assert!(!motor.status().running);
        assert_eq!(
            call(&app, "POST", "/v1/motor/stop", json!({})).await.0,
            StatusCode::OK
        );
        let control_id = connection(&motor);
        let (code, started) = call(
            &app,
            "POST",
            "/v1/experiment/start",
            json!({"name": "Motor interlock"}),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        let experiment_id = started["active"]["id"].clone();
        let (code, error) = call(&app, "PUT", "/v1/motor", command).await;
        assert_eq!(code, StatusCode::CONFLICT);
        assert_eq!(error["error"], "experiment_changed");

        let (code, _) = call(&app, "PUT", "/v1/motor", json!({
            "experiment_id": experiment_id,
            "device_id": "wrong", "control_id": control_id, "speed_percent": 10, "direction": "forward", "timeout_ms": 2000
        })).await;
        assert_eq!(code, StatusCode::CONFLICT);
        let (code, error) = call(&app, "PUT", "/v1/motor", json!({
            "experiment_id": experiment_id,
            "device_id": "motor-1", "control_id": control_id, "speed_percent": 10, "direction": "reverse", "timeout_ms": 2000
        })).await;
        assert_eq!(code, StatusCode::BAD_REQUEST);
        assert_eq!(error["error"], "invalid_motor_command");
        let (code, error) = call(&app, "PUT", "/v1/motor", json!({
            "experiment_id": experiment_id,
            "device_id": "motor-1", "control_id": "old-connection", "speed_percent": 10, "direction": "forward", "timeout_ms": 2000
        })).await;
        assert_eq!(code, StatusCode::CONFLICT);
        assert_eq!(error["error"], "motor_connection_changed");
        let (code, status) = call(&app, "PUT", "/v1/motor", json!({
            "experiment_id": experiment_id,
            "device_id": "motor-1", "control_id": control_id, "speed_percent": 10, "direction": "forward", "timeout_ms": 2000
        })).await;
        assert_eq!(code, StatusCode::OK);
        assert_eq!(status["running"], true);
        tokio::time::sleep(Duration::from_millis(400)).await;
        assert!(motor.status().speed_percent > 0);

        let stopping_app = app.clone();
        let stop_id = experiment_id.clone();
        let stopping = tokio::spawn(async move {
            call(
                &stopping_app,
                "POST",
                "/v1/experiment/prepare-stop",
                json!({"experiment_id": stop_id}),
            )
            .await
        });
        tokio::time::timeout(Duration::from_secs(2), async {
            while !motor.status().stopping {
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
        // Client cancellation must not cancel the latched stop or release the command interlock.
        stopping.abort();
        let (code, error) = call(
            &app,
            "PUT",
            "/v1/motor",
            json!({
                "experiment_id": experiment_id,
                "device_id": "motor-1", "control_id": control_id, "speed_percent": 10,
                "direction": "forward", "timeout_ms": 2000
            }),
        )
        .await;
        assert_eq!(code, StatusCode::CONFLICT);
        assert_eq!(error["error"], "experiment_stopping");
        assert!(!motor.status().running);
        assert_eq!(
            lock(&writes)
                .iter()
                .rev()
                .find(|write| write.as_str() != "H\n")
                .unwrap(),
            SAFE_STOP_COMMAND,
        );
        let (_, active) = call(&app, "GET", "/v1/experiment", json!({})).await;
        assert_eq!(active["active"]["stopping"], true);
        let (code, _) = call(
            &app,
            "POST",
            "/v1/experiment/stop",
            json!({"experiment_id": experiment_id}),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        let (_, active) = call(&app, "GET", "/v1/experiment", json!({})).await;
        assert!(active["active"].is_null());

        let (_, started) = call(
            &app,
            "POST",
            "/v1/experiment/start",
            json!({"name": "Next"}),
        )
        .await;
        let (_, error) = call(
            &app,
            "PUT",
            "/v1/motor",
            json!({
                "experiment_id": experiment_id,
                "device_id": "motor-1", "control_id": connection(&motor), "speed_percent": 10,
                "direction": "forward", "timeout_ms": 2000
            }),
        )
        .await;
        assert_eq!(error["error"], "experiment_changed");
        let (code, _) = call(
            &app,
            "PUT",
            "/v1/motor",
            json!({
                "experiment_id": started["active"]["id"],
                "device_id": "motor-1", "control_id": connection(&motor), "speed_percent": 10,
                "direction": "forward", "timeout_ms": 2000
            }),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        let (code, _) = call(
            &app,
            "POST",
            "/v1/experiment/stop",
            json!({"experiment_id": started["active"]["id"]}),
        )
        .await;
        assert_eq!(code, StatusCode::OK);
        assert!(!motor.status().running);
        motor.close().await.unwrap();
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }

    #[tokio::test]
    async fn http_failed_experiment_motor_stop_stays_locked_until_retried() {
        let directory = tempfile::TempDir::new().unwrap();
        let (journal, task) = crate::journal::JournalHandle::start(
            crate::journal::JournalConfig::for_directory(directory.path(), uuid::Uuid::new_v4()),
        )
        .await
        .unwrap();
        let backend = MockBackend::default();
        let failures = backend.fail_writes.clone();
        let motor =
            Arc::new(MotorController::with_backend(backend, MotorConfig::default(), None).unwrap());
        motor.connect().await.unwrap();
        let app = crate::http::router_with_motor_and_static(
            journal.clone(),
            None,
            Some(motor.clone()),
            Some(crate::experiment::ExperimentConfig {
                directory: directory.path().join("experiments"),
                time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
                camera: None,
                gopro: None,
            }),
            None,
            false,
            None,
        );
        let (_, started) = call(
            &app,
            "POST",
            "/v1/experiment/start",
            json!({"name": "Failed stop"}),
        )
        .await;
        let id = started["active"]["id"].clone();
        let request = json!({
            "experiment_id": id, "device_id": "motor-1", "control_id": connection(&motor),
            "speed_percent": 10, "direction": "forward", "timeout_ms": 2000
        });
        assert_eq!(
            call(&app, "PUT", "/v1/motor", request.clone()).await.0,
            StatusCode::OK
        );
        *lock(&failures) = true;
        let (code, _) = call(
            &app,
            "POST",
            "/v1/experiment/stop",
            json!({"experiment_id": id}),
        )
        .await;
        assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE);
        let (_, active) = call(&app, "GET", "/v1/experiment", json!({})).await;
        assert_eq!(active["active"]["stopping"], true);
        let (_, error) = call(&app, "PUT", "/v1/motor", request).await;
        assert_eq!(error["error"], "experiment_stopping");
        assert_eq!(
            call(
                &app,
                "POST",
                "/v1/experiment/stop",
                json!({"experiment_id": id})
            )
            .await
            .0,
            StatusCode::CONFLICT
        );
        assert_eq!(
            call(
                &app,
                "POST",
                "/v1/experiment/start",
                json!({"name": "Not yet"})
            )
            .await
            .0,
            StatusCode::CONFLICT
        );
        assert_eq!(
            call(
                &app,
                "POST",
                &format!("/v1/experiment/{}/finalization/retry", id.as_str().unwrap()),
                json!({})
            )
            .await
            .0,
            StatusCode::CONFLICT
        );

        *lock(&failures) = false;
        motor.stop_supervisor();
        motor.connect().await.unwrap();
        let log_path = std::path::PathBuf::from(started["active"]["directory"].as_str().unwrap())
            .join("mavlog.json");
        tokio::fs::create_dir(&log_path).await.unwrap();
        let (code, _) = call(
            &app,
            "POST",
            "/v1/experiment/stop",
            json!({"experiment_id": id}),
        )
        .await;
        assert_eq!(code, StatusCode::INTERNAL_SERVER_ERROR);
        let (_, active) = call(&app, "GET", "/v1/experiment", json!({})).await;
        assert_eq!(active["active"]["stopping"], true);
        let (_, error) = call(
            &app,
            "PUT",
            "/v1/motor",
            json!({
                "experiment_id": id, "device_id": "motor-1", "control_id": connection(&motor),
                "speed_percent": 10, "direction": "forward", "timeout_ms": 2000
            }),
        )
        .await;
        assert_eq!(error["error"], "experiment_stopping");
        tokio::fs::remove_dir(&log_path).await.unwrap();
        assert_eq!(
            call(
                &app,
                "POST",
                &format!("/v1/experiment/{}/finalization/retry", id.as_str().unwrap()),
                json!({})
            )
            .await
            .0,
            StatusCode::OK
        );
        assert!(log_path.is_file());
        motor.close().await.unwrap();
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }

    #[tokio::test]
    async fn http_experiment_without_connected_motor_can_stop_but_stale_shutdown_cannot_stop_a_new_experiment()
     {
        let directory = tempfile::TempDir::new().unwrap();
        let (journal, task) = crate::journal::JournalHandle::start(
            crate::journal::JournalConfig::for_directory(directory.path(), uuid::Uuid::new_v4()),
        )
        .await
        .unwrap();
        let backend = MockBackend::default();
        *lock(&backend.fail_scan) = true;
        let motor =
            Arc::new(MotorController::with_backend(backend, MotorConfig::default(), None).unwrap());
        assert!(motor.connect().await.is_err());
        assert!(motor.status().error.is_some());
        let app = crate::http::router_with_motor_and_static(
            journal.clone(),
            None,
            Some(motor.clone()),
            Some(crate::experiment::ExperimentConfig {
                directory: directory.path().join("experiments"),
                time_synchronizer: Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
                camera: None,
                gopro: None,
            }),
            None,
            false,
            None,
        );
        let (_, started) = call(
            &app,
            "POST",
            "/v1/experiment/start",
            json!({"name": "No hardware"}),
        )
        .await;
        let id = started["active"]["id"].clone();
        assert_eq!(
            call(
                &app,
                "POST",
                "/v1/experiment/prepare-stop",
                json!({"experiment_id": id})
            )
            .await
            .0,
            StatusCode::OK
        );
        assert_eq!(
            call(
                &app,
                "POST",
                "/v1/experiment/stop",
                json!({"experiment_id": id})
            )
            .await
            .0,
            StatusCode::OK
        );
        let (_, next) = call(
            &app,
            "POST",
            "/v1/experiment/start",
            json!({"name": "New experiment"}),
        )
        .await;
        let (code, error) = call(
            &app,
            "POST",
            "/v1/experiment/stop",
            json!({"experiment_id": id}),
        )
        .await;
        assert_eq!(code, StatusCode::CONFLICT);
        assert_eq!(error["error"], "experiment_changed");
        let (_, active) = call(&app, "GET", "/v1/experiment", json!({})).await;
        assert_eq!(active["active"]["id"], next["active"]["id"]);
        assert_eq!(active["active"]["stopping"], false);
        assert_eq!(
            call(
                &app,
                "POST",
                "/v1/experiment/stop",
                json!({"experiment_id": next["active"]["id"]})
            )
            .await
            .0,
            StatusCode::OK
        );
        motor.close().await.unwrap();
        journal.shutdown().await.unwrap();
        task.await.unwrap();
    }
}
