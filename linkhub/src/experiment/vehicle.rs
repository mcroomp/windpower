//! Vehicle operations used by experiment artifact collectors.
use super::OnboardLogProgress;
use crate::{
    operations::MavlinkOperations,
    protocol::client::{TransferObserver, TransferSummary},
    transfer::TransferState,
};
use serde_json::Value;
use std::{future::Future, pin::Pin, time::Duration};
const SNAPSHOT_REQUEST_TIMEOUT: Duration = Duration::from_secs(10);
const SNAPSHOT_STALL_TIMEOUT: Duration = Duration::from_secs(15);
const LOG_PACKET_TIMEOUT: Duration = Duration::from_secs(2);
const LOG_MAX_RETRIES: u32 = 10;
const LOG_POLL_INTERVAL: Duration = Duration::from_millis(500);
pub(super) type SnapshotFuture<'a, T> =
    Pin<Box<dyn Future<Output = Result<T, String>> + Send + 'a>>;

/// The vehicle reads experiments need; implemented over MAVLink by
/// [`MavlinkOperations`].
pub trait ExperimentVehicle: Send + Sync + 'static {
    fn read_firmware(&self) -> SnapshotFuture<'_, Value>;
    /// Regular file names in `directory`.
    fn list_scripts<'a>(&'a self, directory: &'a str) -> SnapshotFuture<'a, Vec<String>>;
    fn read_file<'a>(&'a self, path: &'a str, verify_crc: bool) -> SnapshotFuture<'a, Vec<u8>>;
    /// The vehicle's current interval for `message` on this link.
    fn read_message_interval<'a>(&'a self, message: &'a str) -> SnapshotFuture<'a, Value>;
    /// Onboard (DataFlash) logs as `(id, size)`.
    fn list_onboard_logs(&self) -> SnapshotFuture<'_, Vec<(u16, u32)>>;
    fn download_onboard_log<'a>(
        &'a self,
        id: u16,
        progress: OnboardLogProgress<'a>,
    ) -> SnapshotFuture<'a, Vec<u8>>;
}

/// Snapshot file reads run outside the transfer registry and are never cancelled.
struct UnobservedTransfer;

struct CancelOnboardTransfer<'a> {
    operations: &'a MavlinkOperations,
    transfer: Option<u64>,
}

impl Drop for CancelOnboardTransfer<'_> {
    fn drop(&mut self) {
        if let Some(id) = self.transfer {
            self.operations.transfers().cancel(id);
        }
    }
}

impl TransferObserver for UnobservedTransfer {
    fn is_cancelled(&self) -> bool {
        false
    }

    fn cancelled(&self) -> crate::protocol::transport::BoxFuture<'_, ()> {
        Box::pin(std::future::pending())
    }

    fn start(&self, _total_bytes: u64) -> crate::protocol::transport::BoxFuture<'_, ()> {
        Box::pin(async {})
    }

    fn progress(&self, _done: u64, _received: u64, _stats: crate::protocol::stats::TransferStats) {}
}

impl ExperimentVehicle for MavlinkOperations {
    fn read_firmware(&self) -> SnapshotFuture<'_, Value> {
        Box::pin(async move {
            self.autopilot_version(None, None, SNAPSHOT_REQUEST_TIMEOUT)
                .await
                .map_err(|error| format!("AUTOPILOT_VERSION: {error}"))
        })
    }

    fn list_scripts<'a>(&'a self, directory: &'a str) -> SnapshotFuture<'a, Vec<String>> {
        Box::pin(async move {
            let entries = (**self)
                .list_files(directory, SNAPSHOT_REQUEST_TIMEOUT)
                .await
                .map_err(|error| format!("list {directory}: {error}"))?;
            Ok(entries
                .iter()
                .filter(|entry| entry["is_dir"] != Value::Bool(true))
                .filter_map(|entry| entry["name"].as_str().map(str::to_owned))
                .collect())
        })
    }

    fn read_file<'a>(&'a self, path: &'a str, verify_crc: bool) -> SnapshotFuture<'a, Vec<u8>> {
        Box::pin(async move {
            let mut summary = TransferSummary::default();
            self.download_file(
                &UnobservedTransfer,
                path,
                verify_crc,
                SNAPSHOT_STALL_TIMEOUT,
                &mut summary,
            )
            .await
            .map_err(|error| format!("download {path}: {error}"))
        })
    }

    fn read_message_interval<'a>(&'a self, message: &'a str) -> SnapshotFuture<'a, Value> {
        Box::pin(async move {
            self.message_interval(message, SNAPSHOT_REQUEST_TIMEOUT)
                .await
                .map_err(|error| format!("{message} interval: {error}"))
        })
    }

    fn list_onboard_logs(&self) -> SnapshotFuture<'_, Vec<(u16, u32)>> {
        Box::pin(async move {
            let entries = self
                .list_logs(SNAPSHOT_REQUEST_TIMEOUT)
                .await
                .map_err(|error| format!("list onboard logs: {error}"))?;
            entries
                .iter()
                .map(|entry| {
                    let id = entry["id"].as_u64().and_then(|id| u16::try_from(id).ok());
                    let size = entry["size"]
                        .as_u64()
                        .and_then(|size| u32::try_from(size).ok());
                    id.zip(size)
                        .ok_or_else(|| format!("invalid LOG_ENTRY {entry}"))
                })
                .collect()
        })
    }

    /// Runs as an ordinary registry transfer, so it is listed and cancellable
    /// at `/v1/mavlink/transfers` like any other log download.
    fn download_onboard_log<'a>(
        &'a self,
        id: u16,
        mut progress: OnboardLogProgress<'a>,
    ) -> SnapshotFuture<'a, Vec<u8>> {
        Box::pin(async move {
            let transfer = self
                .start_log_download(id, LOG_PACKET_TIMEOUT, LOG_MAX_RETRIES)
                .id;
            let mut cancellation = CancelOnboardTransfer {
                operations: self,
                transfer: Some(transfer),
            };
            loop {
                tokio::time::sleep(LOG_POLL_INTERVAL).await;
                let info = self
                    .transfers()
                    .get(transfer)
                    .ok_or_else(|| format!("log {id} transfer {transfer} was forgotten"))?;
                match info.state {
                    TransferState::Complete => {
                        cancellation.transfer = None;
                        return self
                            .transfers()
                            .content(transfer)
                            .map(|content| content.as_ref().clone())
                            .map_err(|error| format!("log {id}: {error}"));
                    }
                    TransferState::Failed => {
                        cancellation.transfer = None;
                        return Err(format!(
                            "log {id}: {}",
                            info.error.unwrap_or_else(|| "failed".to_owned())
                        ));
                    }
                    TransferState::Cancelled => {
                        cancellation.transfer = None;
                        return Err(format!("log {id}: cancelled"));
                    }
                    TransferState::Running => {
                        progress.update(info.received_bytes, info.total_bytes).await;
                    }
                    TransferState::Queued => {}
                }
            }
        })
    }
}
