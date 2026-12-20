use super::ExperimentError;
use crate::journal::JournalHandle;
use serde_json::Value;
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};
use tokio::{
    fs,
    io::{AsyncWriteExt, BufWriter},
};
const READ_BATCH_RECORDS: usize = 10_000;
use super::finalization::{ArtifactState, ArtifactTask, ArtifactWork, TaskContext};
pub(super) struct JournalTask {
    pub(super) journal: JournalHandle,
    pub(super) path: PathBuf,
    pub(super) header: Value,
    pub(super) first_sequence: u64,
    pub(super) last_sequence: u64,
    pub(super) count: Arc<AtomicU64>,
}

#[async_trait::async_trait]
impl ArtifactWork for JournalTask {
    fn task(&self) -> ArtifactTask {
        ArtifactTask::pending("journal", "Journal save")
    }

    async fn run(&self, context: &TaskContext) -> Result<ArtifactTask, String> {
        context.progress("Saving journal", 0, None, false).await?;
        let count = write_log(
            &self.journal,
            &self.path,
            &self.header,
            self.first_sequence,
            self.last_sequence,
        )
        .await
        .map_err(|error| error.to_string())?;
        self.count.store(count, Ordering::Relaxed);
        Ok(context
            .current()
            .await?
            .finish(ArtifactState::Complete, "Journal saved"))
    }
}

async fn write_log(
    journal: &JournalHandle,
    path: &Path,
    header: &Value,
    first_sequence: u64,
    last_sequence: u64,
) -> Result<u64, ExperimentError> {
    let temporary = path.with_extension("json.partial");
    let write_error = |source| ExperimentError::Write {
        path: path.to_owned(),
        source,
    };
    let result = async {
        let file = fs::File::create(&temporary).await.map_err(write_error)?;
        let mut writer = BufWriter::new(file);
        let mut opening = serde_json::to_string(header).expect("header is serializable");
        opening.pop();
        opening.push_str(",\"records\":[");
        writer
            .write_all(opening.as_bytes())
            .await
            .map_err(write_error)?;
        let mut count = 0_u64;
        let mut cursor = first_sequence.saturating_sub(1);
        'read: loop {
            let read = journal
                .read_after_bounded(cursor, READ_BATCH_RECORDS)
                .await?;
            if read.records.is_empty() {
                break;
            }
            for record in read.records {
                if record.sequence > last_sequence {
                    break 'read;
                }
                cursor = record.sequence;
                let mut line = if count == 0 { "\n" } else { ",\n" }.to_owned();
                line.push_str(
                    &serde_json::to_string(&record.to_api_value()).expect("record is serializable"),
                );
                writer
                    .write_all(line.as_bytes())
                    .await
                    .map_err(write_error)?;
                count += 1;
            }
        }
        writer
            .write_all(format!("\n],\"record_count\":{count}}}\n").as_bytes())
            .await
            .map_err(write_error)?;
        writer.flush().await.map_err(write_error)?;
        writer.get_ref().sync_all().await.map_err(write_error)?;
        drop(writer);
        fs::rename(&temporary, path).await.map_err(write_error)?;
        Ok(count)
    }
    .await;
    if result.is_err() {
        let _ = fs::remove_file(&temporary).await;
    }
    result
}
