use super::camera::{VideoSessions, finalize_video, video_owner};
use super::finalization::{ArtifactState, ArtifactTask, ArtifactWork, TaskContext};
use std::{sync::Arc, time::Duration};
use uuid::Uuid;
pub(super) struct PhoneTask {
    pub(super) videos: Arc<tokio::sync::Mutex<VideoSessions>>,
    pub(super) id: Uuid,
    pub(super) stream: String,
    pub(super) label: String,
}

#[async_trait::async_trait]
impl ArtifactWork for PhoneTask {
    fn task(&self) -> ArtifactTask {
        let mut task = ArtifactTask::pending(
            &format!("phone:{}", self.stream),
            &format!("Phone: {}", self.label),
        );
        task.cancellable = true;
        task.blocks_new_run = true;
        task
    }
    fn retryable(&self) -> bool {
        false
    }

    async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String> {
        loop {
            let videos = {
                let sessions = self.videos.lock().await;
                sessions
                    .previous
                    .as_ref()
                    .filter(|session| session.experiment_id == self.id)
                    .map(|session| {
                        session
                            .streams
                            .iter()
                            .filter(|(stream, _)| {
                                video_owner(stream, &session.owners) == Some(self.stream.as_str())
                            })
                            .map(|(_, video)| video.clone())
                            .collect::<Vec<_>>()
                    })
                    .unwrap_or_default()
            };
            let mut bytes = 0;
            let mut files = Vec::new();
            let mut all_finished = !videos.is_empty();
            for state in videos {
                let mut video = state.lock().await;
                if video.final_sequence.is_some() && !video.info.finished {
                    let path = video.path.clone();
                    context
                        .progress(
                            &format!("Finalizing {}", video.info.file),
                            bytes + video.info.bytes,
                            None,
                            false,
                        )
                        .await?;
                    drop(video);
                    let size = match finalize_video(&path).await {
                        Ok(size) => size,
                        Err(error) => {
                            tracing::error!(experiment_id = %self.id, file = %path.display(), %error, "phone video finalization failed; uploaded original preserved");
                            return Err(error.to_string());
                        }
                    };
                    video = state.lock().await;
                    video.info.bytes = size;
                    video.info.finished = true;
                }
                bytes += video.info.bytes;
                all_finished &= video.info.finished;
                files.push(video.info.file.clone());
            }
            if all_finished {
                let mut task = context.current().await?;
                task.received_bytes = bytes;
                task.total_bytes = Some(bytes);
                return Ok(task.finish(
                    ArtifactState::Complete,
                    &format!("Saved {}", files.join(", ")),
                ));
            }
            context
                .progress("Waiting for final upload and remux", bytes, None, true)
                .await?;
            let mut sessions = self.videos.lock().await;
            let session = sessions
                .previous
                .as_mut()
                .filter(|session| session.experiment_id == self.id)
                .ok_or("Phone recording session is no longer available.")?;
            if session.upload_idle() {
                session.closed_streams.insert(self.stream.clone());
                return Err("No new video fragments were uploaded for 120 seconds. Uploaded bytes are preserved; export the local original if the upload cannot finish.".into());
            }
            drop(sessions);
            tokio::time::sleep(Duration::from_millis(500)).await;
        }
    }

    async fn cancel(&self) -> Result<(), String> {
        if let Some(session) = self
            .videos
            .lock()
            .await
            .previous
            .as_mut()
            .filter(|session| session.experiment_id == self.id)
        {
            session.closed_streams.insert(self.stream.clone());
        }
        Ok(())
    }
}
