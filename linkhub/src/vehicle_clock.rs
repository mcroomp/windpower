use std::{
    collections::VecDeque,
    sync::OnceLock,
    time::{Duration, Instant},
};

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::clock::UtcClock;

const MAX_RTT: Duration = Duration::from_millis(250);
const MAX_AGE: Duration = Duration::from_secs(5);
const WINDOW: Duration = Duration::from_secs(10);

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum TimeQuality {
    Synchronized,
    ReceiveNoSourceTimestamp,
    ReceiveAcquiring,
    ReceiveStale,
    ReceiveNoUtc,
    ReceiveClockDiscontinuity,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
pub struct EventTime {
    pub time_ns: u64,
    pub quality: TimeQuality,
    pub clock_epoch: u64,
    pub round_trip_ns: Option<u64>,
    pub sync_age_ns: Option<u64>,
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    vehicle_ns: u64,
    midpoint: Instant,
    received: Instant,
    rtt: Duration,
}

#[derive(Default)]
pub struct VehicleClock {
    pending: Option<(i64, Instant)>,
    samples: VecDeque<Sample>,
    epoch: u64,
}

impl VehicleClock {
    pub fn request(&mut self, now: Instant) -> i64 {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        let origin = *ORIGIN.get_or_init(|| now);
        let token = i64::try_from(now.duration_since(origin).as_nanos())
            .expect("TIMESYNC clock lifetime")
            + 1;
        self.pending = Some((token, now));
        token
    }

    pub fn mark_sent(&mut self, sent: Instant) {
        self.pending.as_mut().expect("pending TIMESYNC request").1 = sent;
    }

    pub fn observe(&mut self, token: i64, vehicle_ns: i64, received: Instant) {
        let Some((expected, sent)) = self.pending else {
            return;
        };
        if token != expected || vehicle_ns <= 0 {
            tracing::debug!(
                token,
                expected,
                vehicle_ns,
                "ignoring unmatched or invalid TIMESYNC response"
            );
            return;
        }
        self.pending = None;
        let Some(rtt) = received.checked_duration_since(sent) else {
            tracing::debug!("ignoring TIMESYNC response timestamped before its request");
            return;
        };
        if rtt > MAX_RTT {
            tracing::debug!(?rtt, "ignoring delayed TIMESYNC response");
            return;
        }
        let sample = Sample {
            vehicle_ns: vehicle_ns as u64,
            midpoint: sent + rtt / 2,
            received,
            rtt,
        };
        if let Some(last) = self.samples.back() {
            let host_delta = sample.midpoint.duration_since(last.midpoint);
            let vehicle_delta = sample.vehicle_ns.checked_sub(last.vehicle_ns);
            let tolerance = Duration::from_millis(50) + sample.rtt + last.rtt + host_delta / 100;
            if vehicle_delta
                .is_none_or(|delta| Duration::from_nanos(delta).abs_diff(host_delta) > tolerance)
            {
                self.samples.clear();
                self.epoch += 1;
                tracing::warn!(
                    epoch = self.epoch,
                    "vehicle clock discontinuity; reacquiring TIMESYNC"
                );
            }
        }
        self.samples
            .retain(|old| received.duration_since(old.received) <= WINDOW);
        self.samples.push_back(sample);
    }

    pub fn event_time(
        &self,
        name: &str,
        fields: &Map<String, Value>,
        received: Instant,
        received_utc_ns: u64,
        clock: &UtcClock,
    ) -> EventTime {
        let mut result = EventTime {
            time_ns: received_utc_ns,
            quality: TimeQuality::ReceiveNoSourceTimestamp,
            clock_epoch: self.epoch,
            round_trip_ns: None,
            sync_age_ns: None,
        };
        let Some(last) = self.samples.back() else {
            if has_boot_timestamp(name, fields) {
                result.quality = TimeQuality::ReceiveAcquiring;
            }
            return result;
        };
        let Some(vehicle_ns) = boot_timestamp_ns(name, fields, last.vehicle_ns) else {
            return result;
        };
        result.quality = TimeQuality::ReceiveAcquiring;
        let age = received.saturating_duration_since(last.received);
        result.sync_age_ns = Some(age.as_nanos() as u64);
        if age > MAX_AGE {
            result.quality = TimeQuality::ReceiveStale;
            return result;
        }
        if self.samples.len() < 3 {
            return result;
        }
        let best = self
            .samples
            .iter()
            .min_by_key(|sample| sample.rtt)
            .expect("samples");
        result.round_trip_ns = Some(best.rtt.as_nanos() as u64);
        let event = if vehicle_ns >= best.vehicle_ns {
            best.midpoint
                .checked_add(Duration::from_nanos(vehicle_ns - best.vehicle_ns))
        } else {
            best.midpoint
                .checked_sub(Duration::from_nanos(best.vehicle_ns - vehicle_ns))
        };
        let Some(event) = event else {
            result.quality = TimeQuality::ReceiveClockDiscontinuity;
            return result;
        };
        // A rebooted, wrapped incorrectly, or accelerated clock must not produce plausible UTC.
        if event > received + MAX_RTT || received.saturating_duration_since(event) > WINDOW {
            result.quality = TimeQuality::ReceiveClockDiscontinuity;
            return result;
        }
        let Some(utc) = clock.utc_at(event) else {
            result.quality = TimeQuality::ReceiveNoUtc;
            return result;
        };
        result.time_ns = utc;
        result.quality = TimeQuality::Synchronized;
        result
    }
}

fn has_boot_timestamp(name: &str, fields: &Map<String, Value>) -> bool {
    fields.contains_key("time_boot_ms")
        || matches!(
            name,
            "SERVO_OUTPUT_RAW" | "DEBUG_FLOAT_ARRAY" | "DEBUG_VECT"
        )
}

fn boot_timestamp_ns(name: &str, fields: &Map<String, Value>, reference_ns: u64) -> Option<u64> {
    if let Some(value) = fields.get("time_boot_ms").and_then(Value::as_u64) {
        return unwrap_counter(value, 1_000_000, reference_ns);
    }
    let value = fields.get("time_usec")?.as_u64()?;
    match name {
        "SERVO_OUTPUT_RAW" => unwrap_counter(value, 1_000, reference_ns),
        "DEBUG_FLOAT_ARRAY" | "DEBUG_VECT" => value.checked_mul(1_000),
        _ => None,
    }
}

fn unwrap_counter(value: u64, unit_ns: u64, reference_ns: u64) -> Option<u64> {
    if value > u64::from(u32::MAX) {
        return None;
    }
    let period = (1_u64 << 32) * unit_ns;
    let base = reference_ns / period * period;
    [
        base.checked_sub(period),
        Some(base),
        base.checked_add(period),
    ]
    .into_iter()
    .flatten()
    .filter_map(|epoch| epoch.checked_add(value * unit_ns))
    .min_by_key(|candidate| candidate.abs_diff(reference_ns))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::clock::{TimeSynchronizer, tests::TestSynchronizer};
    use serde_json::json;

    fn sample(clock: &mut VehicleClock, sent: Instant, vehicle_ns: i64, rtt: Duration) {
        let token = clock.request(sent);
        clock.observe(token, vehicle_ns, sent + rtt);
    }

    #[tokio::test]
    async fn records_source_time_in_ntp_utc_instead_of_delayed_arrival() {
        let utc = UtcClock::default();
        utc.synchronize(
            &TestSynchronizer(Ok(5_000_000_000))
                .synchronize()
                .await
                .unwrap(),
        );
        let start = Instant::now();
        let mut clock = VehicleClock::default();
        for i in 0..3 {
            sample(
                &mut clock,
                start + Duration::from_secs(i),
                (10 + i as i64) * 1_000_000_000,
                Duration::from_millis(if i == 0 { 100 } else { 10 }),
            );
        }
        let fields = json!({"time_boot_ms": 12_050}).as_object().unwrap().clone();
        let received = start + Duration::from_millis(2_200);
        let event = clock.event_time(
            "ATTITUDE",
            &fields,
            received,
            utc.utc_at(received).unwrap(),
            &utc,
        );
        assert_eq!(event.quality, TimeQuality::Synchronized);
        assert_eq!(
            event.time_ns,
            utc.utc_at(start + Duration::from_millis(2_055)).unwrap()
        );
        assert_eq!(event.round_trip_ns, Some(10_000_000));
        assert_eq!(
            clock
                .event_time("PID_TUNING", &Map::new(), received, 123, &utc)
                .quality,
            TimeQuality::ReceiveNoSourceTimestamp
        );
        assert_eq!(
            clock
                .event_time("ATTITUDE", &fields, received, 123, &UtcClock::default())
                .quality,
            TimeQuality::ReceiveNoUtc
        );
        assert_eq!(
            clock
                .event_time(
                    "ATTITUDE",
                    &fields,
                    received + Duration::from_secs(6),
                    123,
                    &utc
                )
                .quality,
            TimeQuality::ReceiveStale
        );
    }

    #[test]
    fn rejects_unmatched_delayed_and_discontinuous_clocks() {
        let mut clock = VehicleClock::default();
        let start = Instant::now();
        let token = clock.request(start);
        clock.observe(token + 1, 10_000_000_000, start + Duration::from_millis(10));
        assert!(clock.samples.is_empty());
        clock.observe(token, 10_000_000_000, start + Duration::from_secs(1));
        assert!(clock.samples.is_empty());
        for i in 0..3 {
            sample(
                &mut clock,
                start + Duration::from_secs(i),
                (10 + i as i64) * 1_000_000_000,
                Duration::from_millis(10),
            );
        }
        sample(
            &mut clock,
            start + Duration::from_secs(3),
            100_000_000,
            Duration::from_millis(10),
        );
        assert_eq!(clock.epoch, 1);
        assert_eq!(clock.samples.len(), 1);
        sample(
            &mut clock,
            start + Duration::from_secs(4),
            10_100_000_000,
            Duration::from_millis(10),
        );
        assert_eq!(clock.epoch, 2);
        assert_eq!(clock.samples.len(), 1);
    }

    #[test]
    fn decodes_only_known_boot_fields_and_unwraps_counters() {
        let wrap_us = (1_u64 << 32) * 1_000;
        assert_eq!(
            boot_timestamp_ns(
                "SERVO_OUTPUT_RAW",
                json!({"time_usec": 100}).as_object().unwrap(),
                wrap_us + 200_000
            ),
            Some(wrap_us + 100_000)
        );
        let wrap_ms = (1_u64 << 32) * 1_000_000;
        assert_eq!(
            boot_timestamp_ns(
                "ATTITUDE",
                json!({"time_boot_ms": 100}).as_object().unwrap(),
                wrap_ms + 200_000_000
            ),
            Some(wrap_ms + 100_000_000)
        );
        assert_eq!(
            boot_timestamp_ns(
                "GPS_RAW_INT",
                json!({"time_usec": 123}).as_object().unwrap(),
                123_000
            ),
            None
        );
        assert_eq!(
            boot_timestamp_ns(
                "DEBUG_FLOAT_ARRAY",
                json!({"time_usec": 123_000}).as_object().unwrap(),
                123_000_000
            ),
            Some(123_000_000)
        );
    }
}
