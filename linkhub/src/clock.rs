//! Experiment UTC, independent of subsequent changes to the operating-system clock.

use std::{
    net::SocketAddr,
    sync::{Arc, RwLock},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

use async_trait::async_trait;
use futures_util::future::join_all;
use serde::Serialize;
use sntpc::{NtpContext, NtpTimestampGenerator};
use sntpc_net_tokio::UdpSocketWrapper;
use tokio::{net::UdpSocket, sync::Mutex, time::timeout};

use crate::records::wall_time_ns;

const QUERY_TIMEOUT: Duration = Duration::from_secs(4);
const MIN_QUERY_INTERVAL: Duration = Duration::from_secs(60);

#[derive(Clone, Copy, Debug)]
struct Anchor {
    utc_ns: u64,
    instant: Instant,
}

#[derive(Clone, Debug, Default)]
pub struct UtcClock {
    anchor: Arc<RwLock<Option<Anchor>>>,
}

impl UtcClock {
    #[must_use]
    pub fn utc_at(&self, instant: Instant) -> Option<u64> {
        let anchor = (*self.anchor.read().expect("UTC clock lock"))?;
        if instant >= anchor.instant {
            anchor
                .utc_ns
                .checked_add(u64::try_from(instant.duration_since(anchor.instant).as_nanos()).ok()?)
        } else {
            anchor
                .utc_ns
                .checked_sub(u64::try_from(anchor.instant.duration_since(instant).as_nanos()).ok()?)
        }
    }

    #[must_use]
    pub fn now_ns(&self) -> u64 {
        let anchor = *self.anchor.read().expect("UTC clock lock");
        match anchor {
            Some(anchor) => anchor.utc_ns.saturating_add(
                u64::try_from(anchor.instant.elapsed().as_nanos()).expect("clock lifetime"),
            ),
            None => wall_time_ns(),
        }
    }

    pub fn synchronize(&self, sample: &TimeSample) -> ClockSynchronization {
        *self.anchor.write().expect("UTC clock lock") = Some(sample.anchor);
        ClockSynchronization::Synchronized {
            server: sample.server.clone(),
            offset_ns: sample.offset_ns,
            round_trip_ns: sample.round_trip_ns,
            stratum: sample.stratum,
            synchronized_at_ns: sample.anchor.utc_ns,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum ClockSynchronization {
    Synchronized {
        server: String,
        offset_ns: i64,
        round_trip_ns: u64,
        stratum: u8,
        synchronized_at_ns: u64,
    },
    Failed {
        error: String,
    },
}

impl ClockSynchronization {
    #[must_use]
    pub const fn synchronized(&self) -> bool {
        matches!(self, Self::Synchronized { .. })
    }
}

#[derive(Clone, Debug)]
pub struct TimeSample {
    anchor: Anchor,
    server: String,
    offset_ns: i64,
    round_trip_ns: u64,
    stratum: u8,
}

#[async_trait]
pub trait TimeSynchronizer: Send + Sync + std::fmt::Debug {
    async fn synchronize(&self) -> Result<TimeSample, String>;
}

#[derive(Debug)]
pub struct NtpSynchronizer {
    servers: Vec<String>,
    cached: Mutex<Option<TimeSample>>,
}

impl Default for NtpSynchronizer {
    fn default() -> Self {
        Self {
            servers: [
                "0.pool.ntp.org:123",
                "1.pool.ntp.org:123",
                "2.pool.ntp.org:123",
            ]
            .map(str::to_owned)
            .to_vec(),
            cached: Mutex::new(None),
        }
    }
}

#[async_trait]
impl TimeSynchronizer for NtpSynchronizer {
    async fn synchronize(&self) -> Result<TimeSample, String> {
        let mut cached = self.cached.lock().await;
        if let Some(sample) = cached.as_ref()
            && sample.anchor.instant.elapsed() < MIN_QUERY_INTERVAL
        {
            return Ok(sample.clone());
        }
        let results = join_all(self.servers.iter().map(|server| async move {
            timeout(QUERY_TIMEOUT, query(server))
                .await
                .map_err(|_| format!("{server}: NTP query timed out"))?
                .map_err(|error| format!("{server}: {error}"))
        }))
        .await;
        let mut best: Option<TimeSample> = None;
        let mut errors = Vec::new();
        for result in results {
            match result {
                Ok(sample) => {
                    if best
                        .as_ref()
                        .is_none_or(|old| sample.round_trip_ns < old.round_trip_ns)
                    {
                        best = Some(sample);
                    }
                }
                Err(error) => errors.push(error),
            }
        }
        match best {
            Some(sample) => {
                *cached = Some(sample.clone());
                Ok(sample)
            }
            None => Err(format!("NTP synchronization failed: {}", errors.join("; "))),
        }
    }
}

#[derive(Clone, Copy)]
struct MonotonicTimestamp {
    start: Instant,
    system_start: Duration,
    current: Duration,
}

impl MonotonicTimestamp {
    fn new() -> Result<Self, String> {
        let start = Instant::now();
        let system_start = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|error| format!("system clock precedes Unix epoch: {error}"))?;
        Ok(Self {
            start,
            system_start,
            current: system_start,
        })
    }
}

impl NtpTimestampGenerator for MonotonicTimestamp {
    fn init(&mut self) {
        self.current = self.system_start + self.start.elapsed();
    }

    fn timestamp_sec(&self) -> u64 {
        self.current.as_secs()
    }

    fn timestamp_subsec_micros(&self) -> u32 {
        self.current.subsec_micros()
    }
}

async fn query(server: &str) -> Result<TimeSample, String> {
    let address = tokio::net::lookup_host(server)
        .await
        .map_err(|error| format!("resolve server: {error}"))?
        .next()
        .ok_or_else(|| "server has no addresses".to_owned())?;
    query_address(address).await
}

async fn query_address(address: SocketAddr) -> Result<TimeSample, String> {
    let socket = UdpSocket::bind(if address.is_ipv4() {
        "0.0.0.0:0"
    } else {
        "[::]:0"
    })
    .await
    .map_err(|error| format!("bind NTP socket: {error}"))?;
    let generator = MonotonicTimestamp::new()?;
    let result = sntpc::get_time(
        address,
        &UdpSocketWrapper::from(socket),
        NtpContext::new(generator),
    )
    .await
    .map_err(|error| format!("invalid NTP exchange: {error:?}"))?;
    if result.leap_indicator == 3 || !(1..=15).contains(&result.stratum) {
        return Err("NTP server is not synchronized".to_owned());
    }
    let offset_ns = result
        .offset
        .checked_mul(1_000)
        .ok_or_else(|| "NTP offset exceeds nanosecond range".to_owned())?;
    let round_trip_ns = result
        .roundtrip
        .checked_mul(1_000)
        .ok_or_else(|| "NTP round trip exceeds nanosecond range".to_owned())?;
    let instant = Instant::now();
    let local_ns = (generator.system_start + instant.duration_since(generator.start)).as_nanos();
    let utc_ns = corrected_ns(local_ns, offset_ns)?;
    Ok(TimeSample {
        anchor: Anchor { utc_ns, instant },
        server: address.to_string(),
        offset_ns,
        round_trip_ns,
        stratum: result.stratum,
    })
}

fn corrected_ns(local_ns: u128, offset_ns: i64) -> Result<u64, String> {
    let local = i128::try_from(local_ns).map_err(|_| "local timestamp exceeds range")?;
    let corrected = local
        .checked_add(i128::from(offset_ns))
        .ok_or_else(|| "corrected UTC exceeds arithmetic range".to_owned())?;
    u64::try_from(corrected).map_err(|_| "corrected UTC exceeds nanosecond range".to_owned())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    #[derive(Debug)]
    pub(crate) struct TestSynchronizer(pub(crate) Result<i64, String>);

    #[async_trait]
    impl TimeSynchronizer for TestSynchronizer {
        async fn synchronize(&self) -> Result<TimeSample, String> {
            let offset_ns = self.0.clone()?;
            Ok(TimeSample {
                anchor: Anchor {
                    utc_ns: corrected_ns(u128::from(wall_time_ns()), offset_ns)?,
                    instant: Instant::now(),
                },
                server: "test".to_owned(),
                offset_ns,
                round_trip_ns: 2_000_000,
                stratum: 2,
            })
        }
    }

    #[test]
    fn corrects_signed_offsets_without_wrapping() {
        assert_eq!(corrected_ns(100, -30).unwrap(), 70);
        assert!(corrected_ns(0, -1).is_err());
        assert!(corrected_ns(u128::from(u64::MAX), 1).is_err());
        assert!(corrected_ns(u128::MAX, 1).is_err());
        assert!(corrected_ns(i128::MAX as u128, 1).is_err());
    }

    #[tokio::test]
    async fn shares_monotonic_anchor_without_changing_system_time() {
        let clock = UtcClock::default();
        let clone = clock.clone();
        let sample = TestSynchronizer(Ok(5_000_000_000))
            .synchronize()
            .await
            .unwrap();
        let status = clock.synchronize(&sample);
        assert!(status.synchronized());
        assert_eq!(
            clone.utc_at(sample.anchor.instant - Duration::from_secs(1)),
            Some(sample.anchor.utc_ns - 1_000_000_000)
        );
        assert_eq!(
            clone.utc_at(sample.anchor.instant + Duration::from_secs(1)),
            Some(sample.anchor.utc_ns + 1_000_000_000)
        );
        assert!(UtcClock::default().utc_at(Instant::now()).is_none());
        let before = clone.now_ns();
        tokio::time::sleep(Duration::from_millis(10)).await;
        assert!(clock.now_ns() >= before + 5_000_000);
        assert!(clone.now_ns().abs_diff(wall_time_ns() + 5_000_000_000) < 100_000_000);
        assert!(UtcClock::default().now_ns().abs_diff(wall_time_ns()) < 100_000_000);
    }

    async fn ntp_server(leap: u8) -> (String, tokio::task::JoinHandle<()>) {
        let socket = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let address = socket.local_addr().unwrap().to_string();
        let task = tokio::spawn(async move {
            let mut request = [0; 48];
            let (_, peer) = socket.recv_from(&mut request).await.unwrap();
            let mut reply = [0; 48];
            reply[0] = (leap << 6) | (4 << 3) | 4;
            reply[1] = 2;
            reply[2] = 6;
            reply[3] = (-20_i8) as u8;
            reply[24..32].copy_from_slice(&request[40..48]);
            let utc_ns = u128::from(wall_time_ns()) + 2_000_000_000;
            let seconds = (utc_ns / 1_000_000_000) + 2_208_988_800;
            let fraction = ((utc_ns % 1_000_000_000) << 32) / 1_000_000_000;
            let timestamp = ((seconds << 32) | fraction) as u64;
            for start in [16, 32, 40] {
                reply[start..start + 8].copy_from_slice(&timestamp.to_be_bytes());
            }
            socket.send_to(&reply, peer).await.unwrap();
        });
        (address, task)
    }

    #[tokio::test]
    async fn validates_exchange_and_reuses_recent_sync_without_polling_again() {
        let (server, task) = ntp_server(0).await;
        let sync = NtpSynchronizer {
            servers: vec![server],
            cached: Mutex::new(None),
        };
        let first = sync.synchronize().await.unwrap();
        task.await.unwrap();
        assert!(first.offset_ns.abs_diff(2_000_000_000) < 100_000_000);
        let second = sync.synchronize().await.unwrap();
        assert_eq!(first.anchor.instant, second.anchor.instant);
        assert_eq!(first.offset_ns, second.offset_ns);
    }

    #[tokio::test]
    async fn rejects_unsynchronized_server() {
        let (server, task) = ntp_server(3).await;
        let sync = NtpSynchronizer {
            servers: vec![server],
            cached: Mutex::new(None),
        };
        assert!(
            sync.synchronize()
                .await
                .unwrap_err()
                .contains("NTP synchronization failed")
        );
        task.await.unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn bounds_an_unanswered_query() {
        let socket = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let sync = NtpSynchronizer {
            servers: vec![socket.local_addr().unwrap().to_string()],
            cached: Mutex::new(None),
        };
        assert!(sync.synchronize().await.unwrap_err().contains("timed out"));
    }

    #[tokio::test]
    #[ignore = "queries public NTP servers; run explicitly for network verification"]
    async fn live_ntp_sync() {
        let sample = NtpSynchronizer::default().synchronize().await.unwrap();
        println!(
            "server={} offset_milliseconds={:.3} round_trip_milliseconds={:.3} stratum={}",
            sample.server,
            sample.offset_ns as f64 / 1e6,
            sample.round_trip_ns as f64 / 1e6,
            sample.stratum
        );
        assert!(UtcClock::default().synchronize(&sample).synchronized());
    }
}
