use std::process::Output;

use tempfile::TempDir;

use super::snapshot::{
    PARAM_PACK_FILE, PARAMETERS_FILE, SCRIPTS_DIRECTORY, SNAPSHOT_FILE, SNAPSHOT_STREAMS,
};
use super::*;
use std::time::Duration;

use super::camera::finalize_video;
use super::onboard_logs_task::ONBOARD_LOGS_FILE;
use super::snapshot::{capture_snapshot, snapshot_script_path};
use super::vehicle::SnapshotFuture;
use crate::protocol::client::PARAM_PACK_PATH;
use sha2::{Digest, Sha256};

use crate::{
    journal::JournalConfig,
    records::{Direction, MavlinkFrame, RecordPayload},
};

#[test]
fn recording_stream_ownership_distinguishes_devices_and_generated_suffixes() {
    let owners = ["phone", "phone-abcd", "other"]
        .into_iter()
        .map(str::to_owned)
        .collect();
    assert_eq!(
        camera::video_owner("phone-abcd", &owners),
        Some("phone-abcd")
    );
    assert_eq!(camera::video_owner("phone-1234", &owners), Some("phone"));
    assert_eq!(
        camera::video_owner("phone-abcd-1234", &owners),
        Some("phone-abcd")
    );
    assert_eq!(
        camera::video_owner("phone-1234abcd", &owners),
        Some("phone")
    );
    assert_eq!(
        camera::video_owner("phone-abcd-1234abcd", &owners),
        Some("phone-abcd")
    );
    assert_eq!(camera::video_owner("phone-", &owners), None);
    assert_eq!(camera::video_owner("phone-xyz1", &owners), None);
    assert_eq!(camera::video_owner("phone-", &owners), None);
    assert_eq!(camera::video_owner("other-1234", &owners), Some("other"));
    // Older camera pages used eight-digit recording suffixes.
    assert_eq!(
        camera::video_owner("other-4ae2af94", &owners),
        Some("other")
    );
    assert_eq!(camera::video_owner("phone-abcd12", &owners), Some("phone"));
}

#[tokio::test]
async fn stopped_phone_upload_stays_visible_until_whole_job_cancellation() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal,
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    store
        .cameras
        .heartbeat("phone", "Tripod", None, None)
        .unwrap();
    let active = store.start("Phone", "", None).await.unwrap();
    store
        .cameras
        .append_video(
            active.id,
            "phone-1234",
            0,
            false,
            "video/webm",
            b"saved bytes",
        )
        .await
        .unwrap();
    let saved = store.stop().await.unwrap();
    store
        .cameras
        .heartbeat("late", "New phone", None, None)
        .unwrap();
    assert!(!store.cameras.expected().contains_key("late"));
    assert!(store.active().is_none());
    assert!(saved.path.exists());
    assert!(store.start("Too soon", "", None).await.is_err());
    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let job = store.artifacts.status.get(active.id).await.unwrap();
            if job
                .tasks
                .iter()
                .any(|task| task.id == "phone:phone" && task.received_bytes == 11)
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    store.artifacts.status.cancel(active.id).await.unwrap();
    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            if store
                .artifacts
                .status
                .get(active.id)
                .await
                .unwrap()
                .complete
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    let job = store.artifacts.status.get(active.id).await.unwrap();
    let phone = job
        .tasks
        .iter()
        .find(|task| task.id == "phone:phone")
        .unwrap();
    assert_eq!(phone.state, ArtifactState::Cancelled);
    assert_eq!(phone.received_bytes, 11);
    assert_eq!(
        fs::read(active.directory.join("video-phone-1234.webm"))
            .await
            .unwrap(),
        b"saved bytes"
    );
    assert!(
        store
            .cameras
            .append_video(active.id, "phone-1234", 1, true, "video/webm", b"late")
            .await
            .is_err()
    );
    assert!(
        store
            .cameras
            .append_video(active.id, "phone-5678", 0, false, "video/webm", b"late")
            .await
            .is_err()
    );
    journal_task.abort();
}

#[tokio::test]
async fn phone_finalization_combines_recording_streams_and_waits_for_each() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal,
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    store
        .cameras
        .heartbeat("b2cca42d", "Tripod", None, None)
        .unwrap();
    let active = store.start("Phone", "", None).await.unwrap();
    let recording = video_fixture(temp.path(), "mp4").await;
    let split = recording.len() / 2;
    store
        .cameras
        .append_video(active.id, "b2cca42d-f9a7", 0, true, "video/mp4", &recording)
        .await
        .unwrap();
    store
        .cameras
        .append_video(
            active.id,
            "b2cca42d-abcd",
            0,
            false,
            "video/mp4",
            &recording[..split],
        )
        .await
        .unwrap();
    store
        .cameras
        .heartbeat("b2cca42d", "Tripod", Some(active.id), None)
        .unwrap();
    store.stop().await.unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let job = store.artifacts.status.get(active.id).await.unwrap();
            let phones: Vec<_> = job
                .tasks
                .iter()
                .filter(|task| task.id.starts_with("phone:"))
                .collect();
            assert_eq!(phones.len(), 1);
            assert_eq!(phones[0].id, "phone:b2cca42d");
            if phones[0].received_bytes >= split as u64 {
                assert_eq!(phones[0].state, ArtifactState::Running);
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    store
        .cameras
        .append_video(
            active.id,
            "b2cca42d-abcd",
            1,
            true,
            "video/mp4",
            &recording[split..],
        )
        .await
        .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let job = store.artifacts.status.get(active.id).await.unwrap();
            let phone = job
                .tasks
                .iter()
                .find(|task| task.id == "phone:b2cca42d")
                .unwrap();
            if phone.state == ArtifactState::Complete {
                assert!(phone.phase.contains("video-b2cca42d-f9a7.mp4"));
                assert!(phone.phase.contains("video-b2cca42d-abcd.mp4"));
                assert_eq!(phone.total_bytes, Some(phone.received_bytes));
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    journal_task.abort();
}

#[tokio::test]
async fn phone_finalization_accepts_first_recording_chunk_after_stop() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal,
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    store
        .cameras
        .heartbeat("b2cca42d", "Tripod", None, None)
        .unwrap();
    let active = store.start("Late phone", "", None).await.unwrap();
    let recording = video_fixture(temp.path(), "mp4").await;
    store.stop().await.unwrap();
    store
        .cameras
        .append_video(active.id, "b2cca42d-f9a7", 0, true, "video/mp4", &recording)
        .await
        .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let job = store.artifacts.status.get(active.id).await.unwrap();
            let phones: Vec<_> = job
                .tasks
                .iter()
                .filter(|task| task.id.starts_with("phone:"))
                .collect();
            assert_eq!(phones.len(), 1);
            if phones[0].state == ArtifactState::Complete {
                assert!(phones[0].phase.contains("video-b2cca42d-f9a7.mp4"));
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    journal_task.abort();
}

#[tokio::test]
async fn completed_phone_does_not_complete_another_phones_missing_recording() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal,
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    store.cameras.heartbeat("one", "One", None, None).unwrap();
    store.cameras.heartbeat("two", "Two", None, None).unwrap();
    let active = store.start("Two phones", "", None).await.unwrap();
    let recording = video_fixture(temp.path(), "mp4").await;
    store
        .cameras
        .append_video(active.id, "one-abcd", 0, true, "video/mp4", &recording)
        .await
        .unwrap();
    store.stop().await.unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let job = store.artifacts.status.get(active.id).await.unwrap();
            let one = job
                .tasks
                .iter()
                .find(|task| task.id == "phone:one")
                .unwrap();
            let two = job
                .tasks
                .iter()
                .find(|task| task.id == "phone:two")
                .unwrap();
            if one.state == ArtifactState::Complete && two.state == ArtifactState::Running {
                assert_eq!(two.received_bytes, 0);
                assert!(!job.complete);
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    store.artifacts.status.cancel(active.id).await.unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        while !store
            .artifacts
            .status
            .get(active.id)
            .await
            .unwrap()
            .complete
        {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    journal_task.abort();
}

#[tokio::test]
async fn active_run_tracking_recovers_interrupted_work_after_restart() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let directory = temp.path().join("experiments");
    let store = ExperimentStore::new(
        directory.clone(),
        journal,
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    let active = store.start("Interrupted", "", None).await.unwrap();
    assert!(
        !store
            .artifacts
            .status
            .get(active.id)
            .await
            .unwrap()
            .complete
    );
    let recovered = crate::experiment::finalization::FinalizationStore::new(directory);
    let job = recovered.latest(None).await.unwrap().unwrap();
    assert_eq!(job.experiment_id, active.id);
    assert!(job.complete);
    assert_eq!(job.tasks[0].state, ArtifactState::Failed);
    journal_task.abort();
}

fn heartbeat() -> RecordPayload {
    RecordPayload::MavlinkFrame(MavlinkFrame {
        link_id: "test".to_owned(),
        direction: Direction::Rx,
        protocol_version: 2,
        sequence: 0,
        system_id: 1,
        component_id: 1,
        message_id: 0,
        message_name: "HEARTBEAT".to_owned(),
        fields: Map::new(),
        signed: false,
        frame: vec![0xfd],
    })
}

#[test]
fn names_files_by_utc_start_and_slug() {
    assert_eq!(utc_stamp(0), "19700101T000000Z");
    assert_eq!(utc_stamp(1_735_689_599_000_000_000), "20241231T235959Z");
    assert_eq!(utc_stamp(951_782_400_000_000_000), "20000229T000000Z");
    assert_eq!(utc_iso(1_735_689_599_000_000_000), "2024-12-31T23:59:59Z");
    assert_eq!(slug("  Rotor spin-up #3 (5 m/s)!"), "rotor-spin-up-3-5-m-s");
    assert_eq!(slug("***"), "experiment");
}

#[tokio::test]
async fn synchronizes_before_recording_and_reports_a_later_failed_attempt() {
    #[derive(Debug)]
    struct Synchronizer(AtomicU64);

    #[async_trait::async_trait]
    impl crate::clock::TimeSynchronizer for Synchronizer {
        async fn synchronize(&self) -> Result<crate::clock::TimeSample, String> {
            if self.0.fetch_add(1, Ordering::Relaxed) == 0 {
                crate::clock::TimeSynchronizer::synchronize(&crate::clock::tests::TestSynchronizer(
                    Ok(5_000_000_000),
                ))
                .await
            } else {
                Err("NTP query timed out".to_owned())
            }
        }
    }

    let temp = TempDir::new().unwrap();
    let (journal, task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let source = Arc::new(Synchronizer(AtomicU64::new(0)));
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        None,
        source.clone(),
    );
    let before = journal.now_ns();
    let first = store.start("Synchronized", "", None).await.unwrap();
    assert!(first.clock_sync.synchronized());
    assert!(first.started_at_ns >= before + 4_900_000_000);
    assert!(settled_snapshot(&store).await.completed_at_ns.unwrap() >= first.started_at_ns);
    journal.append(heartbeat(), None).await.unwrap();
    let records = journal.records_after(0).await.unwrap();
    assert!(
        records
            .iter()
            .all(|record| record.ingest_time_ns >= first.started_at_ns)
    );
    let first_saved = store.stop().await.unwrap();
    let first_log: Value =
        serde_json::from_slice(&std::fs::read(first_saved.path).unwrap()).unwrap();
    assert_eq!(
        first_log["experiment"]["clock_sync"]["state"],
        "synchronized"
    );

    let second = store.start("Failed sync", "", None).await.unwrap();
    assert!(!second.clock_sync.synchronized());
    assert!(second.started_at_ns >= first.started_at_ns);
    assert!(
        std::fs::read_to_string(second.directory.join(DETAILS_FILE))
            .unwrap()
            .contains("Clock: FAILED: NTP query timed out")
    );
    assert!(store.start("Overlap", "", None).await.is_err());
    assert_eq!(source.0.load(Ordering::Relaxed), 2);
    let mark = store.mark("recording still works").await.unwrap();
    assert!(mark["elapsed_s"].as_f64().unwrap() < 5.0);
    settled_snapshot(&store).await;
    let saved = store.stop().await.unwrap();
    let log: Value = serde_json::from_slice(&std::fs::read(saved.path).unwrap()).unwrap();
    assert_eq!(log["experiment"]["clock_sync"]["state"], "failed");
    assert_eq!(
        log["experiment"]["clock_sync"]["error"],
        "NTP query timed out"
    );
    assert_eq!(log["records"][0]["data"]["level"], "warning");
    journal.shutdown().await.unwrap();
    task.await.unwrap();
}

#[tokio::test]
async fn retries_a_pending_journal_when_the_initial_save_request_never_arrived() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    let active = store.start("Lost save request", "", None).await.unwrap();
    store.begin_stopping(active.id).unwrap();
    let pending = store.artifacts.status.get(active.id).await.unwrap();
    assert!(
        pending
            .tasks
            .iter()
            .any(|task| task.id == "journal" && task.state == ArtifactState::Pending)
    );
    let recovered = store.retry_artifacts(active.id).await.unwrap();
    assert!(
        recovered
            .tasks
            .iter()
            .any(|task| task.id == "journal" && task.state == ArtifactState::Complete)
    );
    assert!(store.active().is_none());
    let saved = store.saved(active.id).unwrap();
    let original = fs::read(&saved.path).await.unwrap();
    tokio::time::timeout(Duration::from_secs(3), async {
        while !store
            .artifacts
            .status
            .get(active.id)
            .await
            .unwrap()
            .complete
        {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    assert!(store.retry_artifacts(active.id).await.is_err());
    assert_eq!(fs::read(&saved.path).await.unwrap(), original);
    journal.shutdown().await.unwrap();
    journal_task.await.unwrap();
}

#[tokio::test]
async fn saves_only_the_experiment_window_and_rejects_overlap() {
    let temp = TempDir::new().expect("temp directory");
    let run_id = Uuid::new_v4();
    let config = JournalConfig::for_directory(temp.path().join("journal"), run_id);
    let (journal, task) = JournalHandle::start(config).await.expect("journal");
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    journal.append(heartbeat(), None).await.expect("before");

    let started = store
        .start(" Spin test ", "bench", None)
        .await
        .expect("start");
    assert_eq!(started.name, "Spin test");
    let directory_name = started
        .directory
        .file_name()
        .unwrap()
        .to_string_lossy()
        .into_owned();
    assert!(directory_name.ends_with(&format!(
        "_spin-test_{}",
        &started.id.simple().to_string()[..8]
    )));
    assert_eq!(
        started.directory.parent(),
        Some(temp.path().join("experiments").as_path())
    );
    let details = std::fs::read_to_string(started.directory.join(DETAILS_FILE)).expect("details");
    assert!(details.starts_with("Name: Spin test\nStarted (UTC): "));
    assert!(details.contains(&format!("Experiment ID: {}\n", started.id)));
    assert!(details.ends_with("What is being tested:\nbench\n"));
    assert!(!started.directory.join(MAVLOG_FILE).exists());
    assert!(matches!(
        store.start("other", "", None).await,
        Err(ExperimentError::AlreadyRunning(_))
    ));
    let snapshot = settled_snapshot(&store).await;
    assert_eq!(snapshot.state, SnapshotState::Failed);
    assert_eq!(
        snapshot.error.as_deref(),
        Some("no MAVLink link is configured")
    );
    journal.append(heartbeat(), None).await.expect("during");
    assert!(matches!(
        store.mark("  ").await,
        Err(ExperimentError::MissingLabel)
    ));
    let mark = store.mark(" collective high ").await.expect("mark");
    assert_eq!(mark["label"], "collective high");
    journal.append(heartbeat(), None).await.expect("during");
    let saved = store.stop().await.expect("stop");
    journal.append(heartbeat(), None).await.expect("after");

    assert!(store.active().is_none());
    assert!(matches!(
        store.stop().await,
        Err(ExperimentError::NotRunning)
    ));
    assert!(matches!(
        store.mark("late").await,
        Err(ExperimentError::NotRunning)
    ));
    assert_eq!(saved.record_count, 6);
    assert_eq!(saved.path, started.directory.join(MAVLOG_FILE));
    let log: Value =
        serde_json::from_slice(&std::fs::read(&saved.path).expect("log")).expect("log JSON");
    assert_eq!(log["experiment"]["name"], "Spin test");
    assert_eq!(log["experiment"]["description"], "bench");
    assert_eq!(log["experiment"]["snapshot"]["state"], "failed");
    assert_eq!(log["experiment"]["telemetry_profile"], Value::Null);
    assert_eq!(log["record_count"], 6);
    let records = log["records"].as_array().expect("records");
    assert_eq!(records.len(), 6);
    assert_eq!(records[0]["data"]["event"], "experiment.started");
    assert_eq!(records[1]["data"]["event"], "experiment.snapshot");
    assert_eq!(records[2]["data"]["message_name"], "HEARTBEAT");
    assert_eq!(records[3]["data"]["event"], "experiment.mark");
    assert_eq!(records[3]["data"]["fields"]["label"], "collective high");
    assert_eq!(records[5]["data"]["event"], "experiment.stopped");

    journal.shutdown().await.expect("shutdown");
    task.await.expect("journal task");
}

#[tokio::test]
async fn new_video_fragments_extend_uploads_but_retries_do_not() {
    let temp = TempDir::new().unwrap();
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let cameras = camera::PhoneCameras::new(journal.clone());
    let id = Uuid::new_v4();
    cameras.heartbeat("phone", "Phone", None, None).unwrap();
    cameras.begin(id, temp.path().to_owned()).await;
    cameras
        .append_video(id, "phone-abcd", 0, false, "video/mp4", b"a")
        .await
        .unwrap();
    cameras.end().await;
    tokio::time::pause();
    for sequence in 1..=2 {
        tokio::time::advance(Duration::from_secs(100)).await;
        cameras
            .append_video(id, "phone-abcd", sequence, false, "video/mp4", b"b")
            .await
            .expect("each new fragment extends the upload window");
    }
    tokio::time::advance(VIDEO_UPLOAD_IDLE_TIMEOUT - Duration::from_secs(1)).await;
    cameras.heartbeat("phone", "Phone", Some(id), None).unwrap();
    let repeated = cameras
        .append_video(id, "phone-abcd", 0, false, "video/mp4", b"a")
        .await
        .unwrap();
    assert_eq!((repeated.chunks, repeated.bytes), (3, 3));
    assert!(matches!(
        cameras
            .append_video(id, "phone-abcd", 4, false, "video/mp4", b"gap")
            .await,
        Err(ExperimentError::VideoOutOfOrder(_))
    ));
    tokio::time::advance(Duration::from_secs(1)).await;
    assert!(matches!(
        cameras
            .append_video(id, "phone-abcd", 3, true, "video/mp4", b"late")
            .await,
        Err(ExperimentError::VideoClosed(_))
    ));
    assert_eq!(
        std::fs::read(temp.path().join("video-phone-abcd.mp4")).unwrap(),
        b"abb"
    );
    journal.shutdown().await.unwrap();
    journal_task.await.unwrap();
}

#[tokio::test]
async fn phone_finalizes_after_uploading_fragments_beyond_two_minutes() {
    let temp = TempDir::new().unwrap();
    let recording = video_fixture(temp.path(), "mp4").await;
    let (journal, journal_task) = JournalHandle::start(JournalConfig::for_directory(
        temp.path().join("journal"),
        Uuid::new_v4(),
    ))
    .await
    .unwrap();
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    store
        .cameras
        .heartbeat("phone", "Phone", None, None)
        .unwrap();
    let active = store.start("Slow phone", "", None).await.unwrap();
    let parts: Vec<_> = recording.chunks(recording.len().div_ceil(3)).collect();
    store
        .cameras
        .append_video(active.id, "phone-abcd", 0, false, "video/mp4", parts[0])
        .await
        .unwrap();
    store.stop().await.unwrap();
    tokio::time::pause();
    for (sequence, data) in parts.iter().enumerate().skip(1) {
        tokio::time::advance(Duration::from_secs(100)).await;
        store
            .cameras
            .append_video(
                active.id,
                "phone-abcd",
                sequence as u64,
                false,
                "video/mp4",
                data,
            )
            .await
            .unwrap();
    }
    tokio::time::resume();
    tokio::time::sleep(Duration::from_millis(600)).await;
    let job = store.artifacts.status.get(active.id).await.unwrap();
    let phone = job
        .tasks
        .iter()
        .find(|task| task.id == "phone:phone")
        .unwrap();
    assert_eq!(phone.state, ArtifactState::Running);
    store
        .cameras
        .append_video(
            active.id,
            "phone-abcd",
            parts.len() as u64,
            true,
            "video/mp4",
            b"",
        )
        .await
        .expect("empty final marker accepted after the buffered fragments");
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let job = store.artifacts.status.get(active.id).await.unwrap();
            let phone = job
                .tasks
                .iter()
                .find(|task| task.id == "phone:phone")
                .unwrap();
            if phone.state == ArtifactState::Complete {
                break;
            }
            assert_ne!(phone.state, ArtifactState::Failed, "{:?}", phone.error);
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    journal.shutdown().await.unwrap();
    journal_task.await.unwrap();
}

#[tokio::test]
async fn appends_ordered_video_chunks_until_after_stop() {
    let temp = TempDir::new().expect("temp directory");
    let config = JournalConfig::for_directory(temp.path().join("journal"), Uuid::new_v4());
    let (journal, task) = JournalHandle::start(config).await.expect("journal");
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    let started = store.start("Video", "", None).await.expect("start");
    let id = started.id;
    let webm = "video/webm;codecs=vp8,opus";
    let recording = video_fixture(temp.path(), "webm").await;
    let split = recording.len() / 2;

    assert!(matches!(
        store
            .cameras
            .append_video(id, "../x", 0, false, webm, b"a")
            .await,
        Err(ExperimentError::InvalidVideo(_))
    ));
    assert!(matches!(
        store
            .cameras
            .append_video(id, "p1", 0, false, "text/plain", b"a")
            .await,
        Err(ExperimentError::InvalidVideo(_))
    ));
    assert!(matches!(
        store
            .cameras
            .append_video(id, "p1", 1, false, webm, b"a")
            .await,
        Err(ExperimentError::VideoOutOfOrder(_))
    ));
    store
        .cameras
        .append_video(id, "p1", 0, false, webm, &recording[..split])
        .await
        .expect("chunk 0");
    let repeated = store
        .cameras
        .append_video(id, "p1", 0, false, webm, &recording[..split])
        .await
        .expect("retry");
    assert_eq!((repeated.chunks, repeated.bytes), (1, split as u64));
    assert!(matches!(
        store
            .cameras
            .append_video(id, "p1", 2, false, webm, b"c")
            .await,
        Err(ExperimentError::VideoOutOfOrder(_))
    ));
    store
        .cameras
        .append_video(id, "p2", 0, false, "video/mp4", b"m")
        .await
        .expect("phone 2");

    store.stop().await.expect("stop");
    let last = store
        .cameras
        .append_video(id, "p1", 1, true, webm, &recording[split..])
        .await
        .expect("final");
    assert!(!last.finished);
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            if store
                .cameras
                .videos(id)
                .await
                .iter()
                .any(|video| video.stream == "p1" && video.finished)
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    let path = started.directory.join("video-p1.webm");
    let finalized = std::fs::read(&path).expect("finalized");
    let retry = store
        .cameras
        .append_video(id, "p1", 1, true, webm, &recording[split..])
        .await
        .expect("final retry");
    assert!(retry.finished);
    assert_eq!(retry.chunks, 2);
    assert_eq!(retry.bytes, finalized.len() as u64);
    assert_eq!(std::fs::read(&path).expect("retry file"), finalized);
    assert!(matches!(
        store
            .cameras
            .append_video(id, "p1", 2, false, webm, b"e")
            .await,
        Err(ExperimentError::VideoOutOfOrder(_))
    ));
    assert!(matches!(
        store
            .cameras
            .append_video(Uuid::new_v4(), "p1", 0, false, webm, b"a")
            .await,
        Err(ExperimentError::VideoClosed(_))
    ));
    assert_ne!(finalized, recording);
    assert_eq!(
        std::fs::read(started.directory.join("video-p2.mp4")).expect("p2"),
        b"m"
    );
    let streams = store.cameras.videos(id).await;
    assert_eq!(streams.len(), 2);

    journal.shutdown().await.expect("shutdown");
    task.await.expect("journal task");
}

async fn ffmpeg(arguments: &[&str]) -> Output {
    let output = tokio::process::Command::new("ffmpeg")
        .args(["-nostdin", "-hide_banner", "-y"])
        .args(arguments)
        .output()
        .await
        .expect("FFmpeg must be installed on PATH for video tests");
    assert!(
        output.status.success(),
        "FFmpeg {}: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    output
}

async fn video_fixture(directory: &Path, extension: &str) -> Vec<u8> {
    let path = directory.join(format!("input.{extension}"));
    let mut arguments = vec![
        "-v",
        "error",
        "-f",
        "lavfi",
        "-i",
        "testsrc2=size=32x32:rate=10",
        "-t",
        "2",
        "-an",
        "-g",
        "5",
        "-c:v",
    ];
    if extension == "mp4" {
        arguments.extend(["libx264", "-movflags", "+frag_keyframe+empty_moov"]);
    } else {
        arguments.extend(["libvpx", "-live", "1"]);
    }
    arguments.push(path.to_str().expect("fixture path"));
    ffmpeg(&arguments).await;
    std::fs::read(path).expect("fixture")
}

fn frame_hashes(output: &Output) -> Vec<String> {
    String::from_utf8(output.stdout.clone())
        .expect("frame hashes")
        .lines()
        .filter(|line| !line.starts_with('#') && !line.is_empty())
        .map(|line| line.rsplit(',').next().expect("hash").trim().to_owned())
        .collect()
}

fn ebml_children(mut bytes: &[u8]) -> Vec<(u64, &[u8])> {
    let mut elements = Vec::new();
    while !bytes.is_empty() {
        let id_len = bytes[0].leading_zeros() as usize + 1;
        let id = bytes[..id_len]
            .iter()
            .fold(0_u64, |value, byte| (value << 8) | u64::from(*byte));
        bytes = &bytes[id_len..];
        let size_len = bytes[0].leading_zeros() as usize + 1;
        let size = bytes[1..size_len].iter().fold(
            usize::from(bytes[0] & (0xff_u16 >> size_len) as u8),
            |value, byte| (value << 8) | usize::from(*byte),
        );
        bytes = &bytes[size_len..];
        elements.push((id, &bytes[..size]));
        bytes = &bytes[size..];
    }
    elements
}

#[tokio::test]
async fn finalizes_video_with_seek_indexes_and_unchanged_packets() {
    let temp = TempDir::new().expect("temp directory");
    for extension in ["webm", "mp4", "mkv"] {
        let recording = video_fixture(temp.path(), extension).await;
        let path = temp.path().join(format!("video.{extension}"));
        std::fs::write(&path, &recording).expect("recording");
        let original = temp.path().join(format!("input.{extension}"));
        let original = original.to_str().expect("original path");
        let path_str = path.to_str().expect("video path");
        let packet_args = [
            "-v",
            "error",
            "-i",
            original,
            "-map",
            "0:v",
            "-c",
            "copy",
            "-f",
            "framehash",
            "-",
        ];
        let original_packets = frame_hashes(&ffmpeg(&packet_args).await);
        assert_eq!(original_packets.len(), 20);

        let bytes = finalize_video(&path).await.expect("finalize");
        let finalized = std::fs::read(&path).expect("indexed video");
        assert_eq!(bytes, finalized.len() as u64);
        assert!(!path.with_extension(format!("indexed.{extension}")).exists());
        assert!(!path.with_extension("source.mp4").exists());
        if extension == "mp4" {
            let mut boxes = Vec::new();
            let mut remaining = finalized.as_slice();
            while !remaining.is_empty() {
                let size =
                    u32::from_be_bytes(remaining[..4].try_into().expect("box size")) as usize;
                boxes.push(&remaining[4..8]);
                remaining = &remaining[size..];
            }
            let moov = boxes.iter().position(|id| *id == b"moov").expect("moov");
            let mdat = boxes.iter().position(|id| *id == b"mdat").expect("mdat");
            assert!(moov < mdat);
            assert!(!boxes.contains(&b"moof".as_slice()));
        } else {
            let segment = ebml_children(&finalized)
                .into_iter()
                .find(|(id, _)| *id == 0x18538067)
                .expect("Segment")
                .1;
            let elements = ebml_children(segment);
            let cues = elements
                .iter()
                .position(|(id, _)| *id == 0x1c53bb6b)
                .expect("Cues");
            let cluster = elements
                .iter()
                .position(|(id, _)| *id == 0x1f43b675)
                .expect("Cluster");
            assert!(cues < cluster);
            let info = elements
                .iter()
                .find(|(id, _)| *id == 0x1549a966)
                .expect("Info")
                .1;
            assert!(
                ebml_children(info).iter().any(|(id, _)| *id == 0x4489),
                "Duration"
            );
        }
        let indexed_packets = ffmpeg(&[
            "-v",
            "error",
            "-i",
            path_str,
            "-map",
            "0:v",
            "-c",
            "copy",
            "-f",
            "framehash",
            "-",
        ])
        .await;
        assert_eq!(frame_hashes(&indexed_packets), original_packets);
        let decoded = ffmpeg(&["-v", "error", "-i", path_str, "-f", "framemd5", "-"]).await;
        let sought = ffmpeg(&[
            "-v",
            "error",
            "-ss",
            "1.4",
            "-i",
            path_str,
            "-frames:v",
            "1",
            "-f",
            "framemd5",
            "-",
        ])
        .await;
        assert_eq!(
            frame_hashes(&sought),
            vec![frame_hashes(&decoded)[14].clone()]
        );
    }
}

#[tokio::test]
async fn finalizes_timestamped_mp4_preserving_exact_original() {
    let temp = TempDir::new().expect("temp directory");
    let mut recording = video_fixture(temp.path(), "mp4").await;
    recording.extend_from_slice(&32_u32.to_be_bytes());
    recording.extend_from_slice(b"prft");
    recording.extend_from_slice(&[1, 0, 0, 0]);
    recording.extend_from_slice(&1_u32.to_be_bytes());
    recording.extend_from_slice(&0xe234_1234_5678_0000_u64.to_be_bytes());
    recording.extend_from_slice(&0_u64.to_be_bytes());
    let path = temp.path().join("video-native.mp4");
    std::fs::write(&path, &recording).expect("recording");
    finalize_video(&path).await.expect("finalize");
    let source = path.with_extension("source.mp4");
    assert_eq!(
        std::fs::read(&source).expect("timestamped original"),
        recording
    );
    let packets = |file: &Path| {
        vec![
            "-v".to_owned(),
            "error".into(),
            "-i".into(),
            file.to_str().expect("path").to_owned(),
            "-map".into(),
            "0:v".into(),
            "-c".into(),
            "copy".into(),
            "-f".into(),
            "framehash".into(),
            "-".into(),
        ]
    };
    let source_args = packets(&source);
    let indexed_args = packets(&path);
    let source_refs: Vec<_> = source_args.iter().map(String::as_str).collect();
    let indexed_refs: Vec<_> = indexed_args.iter().map(String::as_str).collect();
    let original_packets = frame_hashes(&ffmpeg(&source_refs).await);
    assert_eq!(original_packets.len(), 20);
    assert_eq!(frame_hashes(&ffmpeg(&indexed_refs).await), original_packets);
}

#[tokio::test]
async fn finalizes_mp4_with_wrapped_fragment_duration_without_losing_frames() {
    let temp = TempDir::new().unwrap();
    let original = temp.path().join("original.mp4");
    ffmpeg(&[
        "-v",
        "error",
        "-f",
        "lavfi",
        "-i",
        "testsrc2=size=32x32:rate=10",
        "-t",
        "2",
        "-an",
        "-vf",
        "settb=1/1000,setpts=PTS+mod(N\\,2)*10",
        "-fps_mode",
        "passthrough",
        "-enc_time_base",
        "1/1000",
        "-g",
        "5",
        "-c:v",
        "libx264",
        "-movflags",
        "+frag_keyframe+empty_moov",
        original.to_str().unwrap(),
    ])
    .await;
    let mut recording = std::fs::read(&original).unwrap();
    let trun = recording
        .windows(4)
        .position(|bytes| bytes == b"trun")
        .unwrap();
    let flags = u32::from_be_bytes(recording[trun + 4..trun + 8].try_into().unwrap());
    assert_ne!(
        flags & 0x100,
        0,
        "fixture must contain explicit sample durations"
    );
    let samples = u32::from_be_bytes(recording[trun + 8..trun + 12].try_into().unwrap()) as usize;
    let header = 12 + if flags & 1 != 0 { 4 } else { 0 } + if flags & 4 != 0 { 4 } else { 0 };
    let stride = [0x100, 0x200, 0x400, 0x800]
        .iter()
        .filter(|flag| flags & *flag != 0)
        .count()
        * 4;
    let duration = trun + header + (samples - 1) * stride;
    recording[duration..duration + 4].copy_from_slice(&u32::MAX.to_be_bytes());
    let path = temp.path().join("video.mp4");
    std::fs::write(&path, recording).unwrap();

    finalize_video(&path)
        .await
        .expect("wrapped sample duration repaired");
    let hashes = |file: &Path| {
        vec![
            "-v".to_owned(),
            "error".into(),
            "-i".into(),
            file.to_str().unwrap().into(),
            "-map".into(),
            "0:v".into(),
            "-c".into(),
            "copy".into(),
            "-f".into(),
            "framehash".into(),
            "-".into(),
        ]
    };
    let source_args = hashes(&original);
    let repaired_args = hashes(&path);
    let source_refs: Vec<_> = source_args.iter().map(String::as_str).collect();
    let repaired_refs: Vec<_> = repaired_args.iter().map(String::as_str).collect();
    let source_hashes = frame_hashes(&ffmpeg(&source_refs).await);
    let repaired_hashes = frame_hashes(&ffmpeg(&repaired_refs).await);
    assert_eq!(source_hashes.len(), 20);
    assert_eq!(repaired_hashes, source_hashes);
    let output = tokio::process::Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-show_entries",
            "format=duration",
            "-of",
            "json",
        ])
        .arg(&path)
        .output()
        .await
        .expect("FFprobe must be installed on PATH");
    assert!(output.status.success());
    let metadata: Value = serde_json::from_slice(&output.stdout).unwrap();
    let seconds: f64 = metadata["format"]["duration"]
        .as_str()
        .unwrap()
        .parse()
        .unwrap();
    let output = tokio::process::Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-show_entries",
            "format=duration,start_time",
            "-of",
            "json",
        ])
        .arg(&original)
        .output()
        .await
        .unwrap();
    assert!(output.status.success());
    let metadata: Value = serde_json::from_slice(&output.stdout).unwrap();
    let original_duration: f64 = metadata["format"]["duration"]
        .as_str()
        .unwrap()
        .parse()
        .unwrap();
    let original_start: f64 = metadata["format"]["start_time"]
        .as_str()
        .unwrap()
        .parse()
        .unwrap();
    assert!(
        (seconds - (original_duration - original_start)).abs() < 0.02,
        "repaired duration {seconds} differs from source timeline"
    );
}

#[tokio::test]
async fn failed_video_finalization_acknowledges_upload_and_reports_artifact_error() {
    let temp = TempDir::new().expect("temp directory");
    let config = JournalConfig::for_directory(temp.path().join("journal"), Uuid::new_v4());
    let (journal, task) = JournalHandle::start(config).await.expect("journal");
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        None,
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    let started = store.start("Invalid video", "", None).await.expect("start");
    let path = started.directory.join("video-phone.webm");
    for _ in 0..2 {
        let saved = store
            .cameras
            .append_video(started.id, "phone", 0, true, "video/webm", b"invalid")
            .await
            .expect("saved upload acknowledged without remux");
        assert!(!saved.finished);
        assert_eq!(std::fs::read(&path).expect("original"), b"invalid");
        let status = store.cameras.videos(started.id).await;
        assert!(!status[0].finished);
        assert_eq!((status[0].chunks, status[0].bytes), (1, 7));
        assert!(!path.with_extension("indexed.webm").exists());
    }
    assert!(matches!(
        store
            .cameras
            .append_video(started.id, "phone", 1, false, "video/webm", b"later")
            .await,
        Err(ExperimentError::VideoOutOfOrder(_))
    ));
    store.stop().await.expect("stop");
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let job = store.artifacts.status.get(started.id).await.unwrap();
            let phone = job
                .tasks
                .iter()
                .find(|task| task.id == "phone:phone")
                .unwrap();
            if phone.state == ArtifactState::Failed {
                assert!(phone.error.as_deref().unwrap().contains("FFmpeg"));
                assert!(!phone.blocks_new_run);
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    let status = store
        .cameras
        .append_video(started.id, "phone", 0, true, "video/webm", b"invalid")
        .await
        .expect("repeated final upload still acknowledged after mux failure");
    assert!(!status.finished);
    assert_eq!(status.chunks, 1);
    assert_eq!(
        std::fs::read(&path).expect("original preserved"),
        b"invalid"
    );
    journal.shutdown().await.expect("shutdown");
    task.await.expect("journal task");
}

async fn settled_snapshot(store: &ExperimentStore) -> SnapshotStatus {
    for _ in 0..500 {
        let snapshot = store.active().expect("active").snapshot;
        if snapshot.state != SnapshotState::Capturing {
            return snapshot;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    panic!("snapshot did not settle");
}

struct FakeVehicle {
    files: BTreeMap<String, Vec<u8>>,
    /// Onboard logs as `(id, size, content)`; tests change it after start.
    logs: Mutex<Vec<(u16, u32, Vec<u8>)>>,
}

impl ExperimentVehicle for FakeVehicle {
    fn read_firmware(&self) -> SnapshotFuture<'_, Value> {
        Box::pin(async { Ok(json!({"flight_sw_version": 67_570_175})) })
    }

    fn list_scripts<'a>(&'a self, directory: &'a str) -> SnapshotFuture<'a, Vec<String>> {
        Box::pin(async move {
            Ok(self
                .files
                .keys()
                .filter_map(|path| path.strip_prefix(&format!("{directory}/")))
                .map(str::to_owned)
                .collect())
        })
    }

    fn read_file<'a>(&'a self, path: &'a str, _verify: bool) -> SnapshotFuture<'a, Vec<u8>> {
        Box::pin(async move {
            self.files
                .get(path)
                .cloned()
                .ok_or_else(|| format!("no {path}"))
        })
    }

    fn read_message_interval<'a>(&'a self, message: &'a str) -> SnapshotFuture<'a, Value> {
        Box::pin(async move {
            if message == "VIBRATION" {
                return Err("VIBRATION interval: timed out".to_owned());
            }
            Ok(json!({"message": message, "interval_us": 5_000, "rate_hz": 200.0}))
        })
    }

    fn list_onboard_logs(&self) -> SnapshotFuture<'_, Vec<(u16, u32)>> {
        Box::pin(async move {
            Ok(self
                .logs
                .lock()
                .unwrap()
                .iter()
                .map(|(id, size, _)| (*id, *size))
                .collect())
        })
    }

    fn download_onboard_log<'a>(
        &'a self,
        id: u16,
        mut progress: OnboardLogProgress<'a>,
    ) -> SnapshotFuture<'a, Vec<u8>> {
        Box::pin(async move {
            progress.update(0, 0).await;
            progress.update(49, 500).await;
            progress.update(50, 500).await;
            progress.update(51, 500).await;
            self.logs
                .lock()
                .unwrap()
                .iter()
                .find(|(log, _, _)| *log == id)
                .map(|(_, _, content)| content.clone())
                .ok_or_else(|| format!("no log {id}"))
        })
    }
}

#[test]
fn snapshot_scripts_require_plain_filenames_on_every_platform() {
    let directory = Path::new("snapshot");
    for name in [
        "C:rawes.lua",
        "C:\\rawes.lua",
        "\\\\server\\share\\rawes.lua",
        "rawes.lua:payload.lua",
        "../rawes.lua",
        "/rawes.lua",
        "sub/rawes.lua",
        "sub\\rawes.lua",
        ".hidden.lua",
    ] {
        assert!(
            snapshot_script_path(directory, name).is_err(),
            "accepted unsafe filename {name:?}"
        );
    }
    assert_eq!(
        snapshot_script_path(directory, "rawes.lua").expect("plain filename"),
        directory.join("rawes.lua")
    );
}

#[tokio::test]
async fn snapshot_scripts_do_not_overwrite_existing_files() {
    let temp = TempDir::new().expect("temp directory");
    let scripts = temp.path().join(SCRIPTS_DIRECTORY);
    fs::create_dir(&scripts).await.expect("scripts directory");
    let path = scripts.join("rawes.lua");
    fs::write(&path, b"preserved")
        .await
        .expect("existing script");
    let vehicle = FakeVehicle {
        files: BTreeMap::from([
            (PARAM_PACK_PATH.to_owned(), vec![0x1b, 0x67, 0, 0, 0, 0]),
            ("/APM/scripts/rawes.lua".to_owned(), b"replacement".to_vec()),
        ]),
        logs: Mutex::new(Vec::new()),
    };

    let snapshot =
        capture_snapshot(&vehicle, temp.path(), &crate::clock::UtcClock::default()).await;
    assert_eq!(snapshot.state, SnapshotState::Failed);
    assert!(
        snapshot
            .error
            .as_deref()
            .is_some_and(|error| { error.starts_with("create ") && error.contains("rawes.lua") }),
        "{:?}",
        snapshot.error
    );
    assert_eq!(
        fs::read(&path).await.expect("existing script"),
        b"preserved"
    );
}

#[tokio::test]
async fn captures_parameters_scripts_and_firmware_at_start() {
    let temp = TempDir::new().expect("temp directory");
    let config = JournalConfig::for_directory(temp.path().join("journal"), Uuid::new_v4());
    let (journal, task) = JournalHandle::start(config).await.expect("journal");
    let mut packed = Vec::new();
    packed.extend_from_slice(&0x671b_u16.to_le_bytes());
    packed.extend_from_slice(&1_u16.to_le_bytes());
    packed.extend_from_slice(&1_u16.to_le_bytes());
    packed.extend([4, 0xc0]);
    packed.extend(b"ATC_RAT_YAW_P");
    packed.extend(0.18_f32.to_le_bytes());
    let vehicle = Arc::new(FakeVehicle {
        files: BTreeMap::from([
            (PARAM_PACK_PATH.to_owned(), packed.clone()),
            ("/APM/scripts/rawes.lua".to_owned(), b"-- rawes".to_vec()),
            ("/APM/scripts/notes.txt".to_owned(), b"ignored".to_vec()),
        ]),
        logs: Mutex::new(vec![(4, 100, b"old".to_vec()), (5, 200, b"open".to_vec())]),
    });
    let store = ExperimentStore::new(
        temp.path().join("experiments"),
        journal.clone(),
        Some(vehicle.clone()),
        Arc::new(crate::clock::tests::TestSynchronizer(Ok(0))),
    );
    let started = store
        .start("Snapshot", "", Some("wifi"))
        .await
        .expect("start");
    assert_eq!(started.snapshot.state, SnapshotState::Capturing);

    let snapshot = settled_snapshot(&store).await;
    assert_eq!(
        snapshot.state,
        SnapshotState::Complete,
        "{:?}",
        snapshot.error
    );
    assert_eq!(snapshot.parameter_count, Some(1));
    assert_eq!(snapshot.scripts.len(), 1);
    assert_eq!(snapshot.scripts[0].name, "rawes.lua");
    assert_eq!(
        snapshot.scripts[0].sha256,
        format!("{:x}", Sha256::digest(b"-- rawes"))
    );
    let directory = &started.directory;
    assert_eq!(
        std::fs::read(directory.join(PARAM_PACK_FILE)).unwrap(),
        packed
    );
    assert_eq!(
        std::fs::read(directory.join("scripts").join("rawes.lua")).unwrap(),
        b"-- rawes"
    );
    assert!(!directory.join("scripts").join("notes.txt").exists());
    let parameters: Value =
        serde_json::from_slice(&std::fs::read(directory.join(PARAMETERS_FILE)).unwrap()).unwrap();
    assert_eq!(parameters["parameters"][0]["name"], "ATC_RAT_YAW_P");
    let summary: Value =
        serde_json::from_slice(&std::fs::read(directory.join(SNAPSHOT_FILE)).unwrap()).unwrap();
    assert_eq!(summary["state"], "complete");
    assert_eq!(summary["firmware"]["flight_sw_version"], 67_570_175);
    let intervals = summary["message_intervals"].as_array().expect("intervals");
    assert_eq!(intervals.len(), SNAPSHOT_STREAMS.len());
    assert_eq!(intervals[0]["message"], "ATTITUDE_QUATERNION");
    assert_eq!(intervals[0]["interval_us"], 5_000);
    assert!(
        intervals
            .iter()
            .any(|entry| entry["message"] == "VIBRATION" && entry["error"].is_string())
    );
    assert!(
        std::fs::read_to_string(directory.join(DETAILS_FILE))
            .unwrap()
            .contains("Telemetry profile: wifi\n")
    );

    // Log 5 grew and log 6 is new during the experiment; log 4 is untouched.
    *vehicle.logs.lock().unwrap() = vec![
        (4, 100, b"old".to_vec()),
        (5, 300, b"open+more".to_vec()),
        (6, 50, b"new".to_vec()),
    ];
    let mut events = journal.subscribe();
    store.stop().await.expect("stop");
    let states = tokio::time::timeout(Duration::from_secs(5), async {
        let mut states = Vec::new();
        loop {
            let record = events.recv().await.expect("journal event");
            if let RecordPayload::Diagnostic(event) = &record.payload {
                if event.event != "experiment.onboard_logs" {
                    continue;
                }
                let summary = &event.fields["onboard_logs"];
                states.push((
                    summary["state"].as_str().unwrap().to_owned(),
                    summary["percent"].as_u64(),
                ));
                if summary["state"] == "complete" {
                    return states;
                }
            }
        }
    })
    .await
    .expect("log download events");
    assert_eq!(
        states,
        [
            ("downloading".to_owned(), None),
            ("progress".to_owned(), Some(10)),
            ("progress".to_owned(), Some(10)),
            ("complete".to_owned(), None),
        ]
    );
    let mut onboard = Value::Null;
    for _ in 0..500 {
        if let Ok(bytes) = std::fs::read(directory.join(ONBOARD_LOGS_FILE)) {
            onboard = serde_json::from_slice(&bytes).unwrap();
            if onboard["state"] != "downloading" {
                break;
            }
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(onboard["state"], "complete", "{onboard}");
    let ids: Vec<_> = onboard["logs"]
        .as_array()
        .unwrap()
        .iter()
        .map(|log| log["id"].as_u64().unwrap())
        .collect();
    assert_eq!(ids, [5, 6]);
    assert_eq!(
        std::fs::read(directory.join("onboard-5.BIN")).unwrap(),
        b"open+more"
    );
    assert_eq!(
        std::fs::read(directory.join("onboard-6.BIN")).unwrap(),
        b"new"
    );
    assert!(!directory.join("onboard-4.BIN").exists());

    journal.shutdown().await.expect("shutdown");
    task.await.expect("journal task");
}
