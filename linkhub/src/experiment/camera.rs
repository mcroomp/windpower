//! Phone registration, recording sessions, uploads, and media publication.
use super::ExperimentError;
use crate::journal::JournalHandle;
use base64::{Engine as _, engine::general_purpose::STANDARD as BASE64};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Error, ErrorKind, SeekFrom},
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::{
    fs,
    io::{AsyncReadExt, AsyncSeekExt, AsyncWriteExt},
    time::Instant,
};
use uuid::Uuid;
const MAX_STREAM_ID_CHARS: usize = 32;
pub const VIDEO_UPLOAD_IDLE_TIMEOUT: Duration = Duration::from_secs(120);
pub const CAMERA_TIMEOUT: Duration = Duration::from_secs(10);
const MAX_CAMERA_LABEL_CHARS: usize = 40;
const VIDEO_FINALIZE_TIMEOUT: Duration = Duration::from_secs(120);
#[derive(Clone, Debug, Serialize)]
pub struct VideoStream {
    pub stream: String,
    pub file: String,
    pub bytes: u64,
    pub chunks: u64,
    pub updated_at_ns: u64,
    pub finished: bool,
}

/// Capture metadata and a bounded in-memory thumbnail, never journaled.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct CameraCapture {
    pub width: Option<u32>,
    pub height: Option<u32>,
    pub frame_rate: Option<f64>,
    pub mime_type: Option<String>,
    pub video_bits_per_second: Option<u64>,
    #[serde(skip_serializing)]
    pub preview: Option<String>,
}

/// A phone camera page that has recently sent a heartbeat.
#[derive(Clone, Debug, Serialize)]
pub struct CameraPhone {
    pub stream: String,
    pub label: String,
    /// The experiment the phone reports it is recording, if any.
    pub recording: Option<Uuid>,
    pub capture: Option<CameraCapture>,
    pub last_seen_ns: u64,
}

pub(super) struct VideoState {
    pub(super) info: VideoStream,
    pub(super) path: PathBuf,
    pub(super) final_sequence: Option<u64>,
}

pub(super) struct VideoSession {
    pub(super) experiment_id: Uuid,
    pub(super) directory: PathBuf,
    pub(super) last_chunk_at: Option<Instant>,
    pub(super) streams: BTreeMap<String, Arc<tokio::sync::Mutex<VideoState>>>,
    pub(super) owners: BTreeSet<String>,
    pub(super) closed_streams: BTreeSet<String>,
}

impl VideoSession {
    fn upload_closed(&self, stream: &str) -> bool {
        self.closed_streams.contains(stream)
            || video_owner(stream, &self.owners)
                .is_some_and(|owner| self.closed_streams.contains(owner))
    }

    pub(super) fn upload_idle(&self) -> bool {
        self.last_chunk_at
            .is_some_and(|last| last.elapsed() >= VIDEO_UPLOAD_IDLE_TIMEOUT)
    }
}

#[derive(Default)]
pub(super) struct VideoSessions {
    pub(super) current: Option<VideoSession>,
    pub(super) previous: Option<VideoSession>,
}

impl VideoSessions {
    fn session(&mut self, experiment_id: Uuid) -> Option<&mut VideoSession> {
        if self
            .current
            .as_ref()
            .is_some_and(|session| session.experiment_id == experiment_id)
        {
            return self.current.as_mut();
        }
        self.previous
            .as_mut()
            .filter(|session| session.experiment_id == experiment_id)
    }
}

fn validate_stream_id(stream: &str) -> Result<(), ExperimentError> {
    if stream.is_empty()
        || stream.len() > MAX_STREAM_ID_CHARS
        || !stream
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
    {
        return Err(ExperimentError::InvalidVideo(format!(
            "stream id must be 1-{MAX_STREAM_ID_CHARS} letters, digits, '-' or '_'"
        )));
    }
    Ok(())
}

#[derive(Default)]
struct ExpectedPhones {
    experiment_id: Option<Uuid>,
    phones: BTreeMap<String, String>,
    streams: BTreeSet<String>,
}

pub(super) fn video_owner<'a>(stream: &str, owners: &'a BTreeSet<String>) -> Option<&'a str> {
    if let Some(owner) = owners.get(stream) {
        return Some(owner);
    }
    // Any hex suffix is accepted so an older cached camera page still maps to its
    // phone. A hyphen-free suffix means at most one owner can match.
    owners.iter().map(String::as_str).find(|owner| {
        stream
            .strip_prefix(owner)
            .and_then(|rest| rest.strip_prefix('-'))
            .is_some_and(|suffix| {
                !suffix.is_empty() && suffix.bytes().all(|byte| byte.is_ascii_hexdigit())
            })
    })
}

impl ExpectedPhones {
    fn tasks(&self) -> BTreeMap<String, String> {
        let mut tasks = self.phones.clone();
        let phones = self.phones.keys().cloned().collect();
        for stream in &self.streams {
            if video_owner(stream, &phones).is_none() {
                tasks.insert(stream.clone(), stream.clone());
            }
        }
        tasks
    }
}

pub struct PhoneCameras {
    journal: JournalHandle,
    videos: Arc<tokio::sync::Mutex<VideoSessions>>,
    cameras: Mutex<BTreeMap<String, (CameraPhone, Instant)>>,
    expected: Mutex<ExpectedPhones>,
}

impl PhoneCameras {
    pub(super) fn new(journal: JournalHandle) -> Self {
        Self {
            journal,
            videos: Arc::new(tokio::sync::Mutex::new(VideoSessions::default())),
            cameras: Mutex::new(BTreeMap::new()),
            expected: Mutex::new(ExpectedPhones::default()),
        }
    }

    pub(super) async fn begin(&self, id: Uuid, directory: PathBuf) {
        *self
            .expected
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = ExpectedPhones {
            experiment_id: Some(id),
            phones: self
                .connected()
                .into_iter()
                .map(|phone| (phone.stream, phone.label))
                .collect(),
            streams: BTreeSet::new(),
        };
        self.videos.lock().await.current = Some(VideoSession {
            experiment_id: id,
            directory,
            last_chunk_at: None,
            streams: BTreeMap::new(),
            owners: BTreeSet::new(),
            closed_streams: BTreeSet::new(),
        });
    }

    pub(super) async fn end(&self) {
        self.expected
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .experiment_id = None;
        let owners = self.expected().into_keys().collect();
        let mut sessions = self.videos.lock().await;
        if let Some(mut session) = sessions.current.take() {
            session.last_chunk_at = Some(Instant::now());
            session.owners = owners;
            sessions.previous = Some(session);
        }
    }

    pub(super) fn expected(&self) -> BTreeMap<String, String> {
        self.expected
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .tasks()
    }

    pub(super) fn freeze(&self) -> BTreeMap<String, String> {
        let mut expected = self
            .expected
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        expected.experiment_id = None;
        expected.tasks()
    }

    pub(super) fn sessions(&self) -> Arc<tokio::sync::Mutex<VideoSessions>> {
        self.videos.clone()
    }
    /// Registers a phone and remembers its recording in the current capture.
    pub fn heartbeat(
        &self,
        stream: &str,
        label: &str,
        recording: Option<Uuid>,
        capture: Option<CameraCapture>,
    ) -> Result<(), ExperimentError> {
        validate_stream_id(stream)?;
        if let Some(preview) = capture
            .as_ref()
            .and_then(|capture| capture.preview.as_ref())
            && (preview.len() > 128 * 1024
                || preview
                    .strip_prefix("data:image/jpeg;base64,")
                    .is_none_or(|data| data.is_empty() || BASE64.decode(data).is_err()))
        {
            return Err(ExperimentError::InvalidVideo(
                "camera preview must be a JPEG data URL of at most 128 KiB".to_owned(),
            ));
        }
        let label: String = label.trim().chars().take(MAX_CAMERA_LABEL_CHARS).collect();
        let phone = CameraPhone {
            stream: stream.to_owned(),
            label: if label.is_empty() {
                stream.to_owned()
            } else {
                label
            },
            recording,
            capture,
            last_seen_ns: self.journal.now_ns(),
        };
        {
            let mut expected = self
                .expected
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if expected.experiment_id.is_some() {
                expected
                    .phones
                    .insert(phone.stream.clone(), phone.label.clone());
            }
        }
        self.cameras
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .insert(stream.to_owned(), (phone, Instant::now()));
        Ok(())
    }

    /// Removes a phone's registration; returns whether it was registered.
    pub fn disconnect(&self, stream: &str) -> bool {
        self.cameras
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .remove(stream)
            .is_some()
    }

    /// A phone that sent a heartbeat within [`CAMERA_TIMEOUT`].
    pub fn phone(&self, stream: &str) -> Option<CameraPhone> {
        self.cameras
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .get(stream)
            .filter(|(_, seen)| seen.elapsed() < CAMERA_TIMEOUT)
            .map(|(phone, _)| phone.clone())
    }

    /// Phones that sent a heartbeat within [`CAMERA_TIMEOUT`].
    pub fn connected(&self) -> Vec<CameraPhone> {
        let mut cameras = self
            .cameras
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        cameras.retain(|_, (_, seen)| seen.elapsed() < CAMERA_TIMEOUT);
        cameras.values().map(|(phone, _)| phone.clone()).collect()
    }

    /// Video streams of the given experiment, active or recently stopped.
    pub async fn videos(&self, experiment_id: Uuid) -> Vec<VideoStream> {
        let streams: Vec<_> = self
            .videos
            .lock()
            .await
            .session(experiment_id)
            .map(|session| session.streams.values().cloned().collect())
            .unwrap_or_default();
        let mut videos = Vec::with_capacity(streams.len());
        for stream in streams {
            videos.push(stream.lock().await.info.clone());
        }
        videos
    }

    /// Appends chunk `sequence` of a phone recording. Chunks must arrive in
    /// order starting at 0; a repeated chunk is acknowledged without being
    /// written again so phones can retry after a lost response.
    pub async fn append_video(
        &self,
        experiment_id: Uuid,
        stream: &str,
        sequence: u64,
        last: bool,
        content_type: &str,
        data: &[u8],
    ) -> Result<VideoStream, ExperimentError> {
        validate_stream_id(stream)?;
        let mut sessions = self.videos.lock().await;
        let session = sessions
            .session(experiment_id)
            .ok_or(ExperimentError::VideoClosed(experiment_id))?;
        if session.upload_closed(stream) || session.upload_idle() {
            return Err(ExperimentError::VideoClosed(experiment_id));
        }
        if !session.streams.contains_key(stream) {
            if sequence != 0 {
                return Err(ExperimentError::VideoOutOfOrder(format!(
                    "stream {stream} must start at chunk 0, got {sequence}"
                )));
            }
            let extension = video_extension(content_type).ok_or_else(|| {
                ExperimentError::InvalidVideo(format!(
                    "unsupported video content type {content_type:?}"
                ))
            })?;
            let file = format!("video-{stream}.{extension}");
            let path = session.directory.join(&file);
            fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)
                .await
                .map_err(|source| ExperimentError::Write {
                    path: path.clone(),
                    source,
                })?;
            session.streams.insert(
                stream.to_owned(),
                Arc::new(tokio::sync::Mutex::new(VideoState {
                    info: VideoStream {
                        stream: stream.to_owned(),
                        file,
                        bytes: 0,
                        chunks: 0,
                        updated_at_ns: self.journal.now_ns(),
                        finished: false,
                    },
                    path,
                    final_sequence: None,
                })),
            );
        }
        {
            let mut expected = self
                .expected
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if expected.experiment_id == Some(experiment_id) {
                expected.streams.insert(stream.into());
            }
        }
        let state = Arc::clone(session.streams.get(stream).expect("stream inserted"));
        drop(sessions);
        let mut state = state.lock().await;
        if sequence < state.info.chunks {
            return Ok(state.info.clone());
        }
        if state.final_sequence.is_some() {
            return Err(ExperimentError::VideoOutOfOrder(format!(
                "stream {stream} is already finished"
            )));
        }
        if sequence > state.info.chunks {
            return Err(ExperimentError::VideoOutOfOrder(format!(
                "stream {stream} expects chunk {}, got {sequence}",
                state.info.chunks
            )));
        }
        let write_error = |source| ExperimentError::Write {
            path: state.path.clone(),
            source,
        };
        let mut file = fs::OpenOptions::new()
            .append(true)
            .open(&state.path)
            .await
            .map_err(write_error)?;
        file.write_all(data).await.map_err(write_error)?;
        file.sync_data().await.map_err(write_error)?;
        drop(file);
        state.info.bytes += data.len() as u64;
        state.info.chunks += 1;
        state.info.updated_at_ns = self.journal.now_ns();
        if last {
            state.final_sequence = Some(sequence);
        }
        let mut sessions = self.videos.lock().await;
        let session = sessions
            .session(experiment_id)
            .ok_or(ExperimentError::VideoClosed(experiment_id))?;
        if session.upload_closed(stream) {
            return Err(ExperimentError::VideoClosed(experiment_id));
        }
        if session.last_chunk_at.is_some() {
            session.last_chunk_at = Some(Instant::now());
        }
        Ok(state.info.clone())
    }
}
pub(super) async fn finalize_video(path: &Path) -> Result<u64, ExperimentError> {
    let extension = path.extension().expect("video extension").to_string_lossy();
    let indexed = path.with_extension(format!("indexed.{extension}"));
    let failure = |message| ExperimentError::VideoFinalize {
        path: path.to_owned(),
        message,
    };
    let result = async {
        let mut command = tokio::process::Command::new("ffmpeg");
        command
            .kill_on_drop(true)
            .args(["-nostdin", "-hide_banner", "-loglevel", "error", "-y"]);
        if extension == "mp4" {
            command.args(["-copyts", "-start_at_zero"]);
        }
        command
            .arg("-i")
            .arg(path)
            .args(["-map", "0", "-c", "copy"]);
        if extension == "mp4" {
            // Browser fragments can wrap a negative sample duration to uint32::MAX.
            command.args([
                "-bsf:v",
                "setts=duration='if(eq(NEXT_DTS,NOPTS),DURATION,max(0,NEXT_DTS-DTS))'",
                "-movflags",
                "+faststart",
            ]);
        } else {
            command.args(["-cues_to_front", "1"]);
        }
        let output = tokio::time::timeout(VIDEO_FINALIZE_TIMEOUT, command.arg(&indexed).output())
            .await
            .map_err(|_| failure("FFmpeg timed out after 120 seconds".to_owned()))?
            .map_err(|error| failure(format!("run FFmpeg (required on PATH): {error}")))?;
        if !output.status.success() {
            return Err(failure(format!(
                "FFmpeg {}: {}",
                output.status,
                String::from_utf8_lossy(&output.stderr).trim()
            )));
        }
        let file = fs::OpenOptions::new()
            .write(true)
            .open(&indexed)
            .await
            .map_err(|error| failure(error.to_string()))?;
        file.sync_all()
            .await
            .map_err(|error| failure(error.to_string()))?;
        let bytes = file
            .metadata()
            .await
            .map_err(|error| failure(error.to_string()))?
            .len();
        drop(file);
        if extension == "mp4"
            && mp4_has_clock_metadata(path)
                .await
                .map_err(|error| failure(format!("inspect MP4 clock metadata: {error}")))?
        {
            // Remux can discard prft/UUID boxes or change their track/timebase.
            let source = path.with_extension("source.mp4");
            fs::hard_link(path, &source).await.map_err(|error| {
                failure(format!(
                    "preserve timestamped original {}: {error}",
                    source.display()
                ))
            })?;
        }
        fs::rename(&indexed, path)
            .await
            .map_err(|error| failure(error.to_string()))?;
        Ok(bytes)
    }
    .await;
    if result.is_err()
        && let Err(error) = fs::remove_file(&indexed).await
        && error.kind() != std::io::ErrorKind::NotFound
    {
        tracing::warn!(path = %indexed.display(), %error, "could not remove incomplete indexed video");
    }
    result
}

async fn mp4_has_clock_metadata(path: &Path) -> std::io::Result<bool> {
    let mut file = fs::File::open(path).await?;
    let length = file.metadata().await?.len();
    let mut offset = 0;
    while offset < length {
        if length - offset < 8 {
            return Err(Error::new(ErrorKind::InvalidData, "truncated MP4 header"));
        }
        let mut header = [0; 8];
        file.read_exact(&mut header).await?;
        let size = u32::from_be_bytes(header[..4].try_into().expect("four-byte size"));
        let (size, header_size) = match size {
            0 => (length - offset, 8),
            1 if length - offset >= 16 => (file.read_u64().await?, 16),
            1 => {
                return Err(Error::new(
                    ErrorKind::InvalidData,
                    "truncated MP4 extended size",
                ));
            }
            size => (u64::from(size), 8),
        };
        if size < header_size || size > length - offset {
            return Err(Error::new(ErrorKind::InvalidData, "invalid MP4 box size"));
        }
        if &header[4..] == b"prft" {
            return Ok(true);
        }
        offset += size;
        file.seek(SeekFrom::Start(offset)).await?;
    }
    Ok(false)
}

pub(super) fn video_extension(content_type: &str) -> Option<&'static str> {
    let essence = content_type
        .split(';')
        .next()
        .unwrap_or_default()
        .trim()
        .to_ascii_lowercase();
    match essence.as_str() {
        "video/webm" => Some("webm"),
        "video/mp4" => Some("mp4"),
        "video/x-matroska" => Some("mkv"),
        _ => None,
    }
}
