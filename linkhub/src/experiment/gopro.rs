//! Host worker boundary. Camera wire protocols live in model-specific Python adapters.

use crate::experiment::finalization::TaskContext;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{path::Path, process::Stdio, time::Duration};
use tokio::{
    io::{AsyncBufReadExt, AsyncWriteExt, BufReader},
    process::Command,
};
use uuid::Uuid;

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct GoProConfig {
    #[serde(default = "hero3")]
    pub model: String,
    pub host: String,
    token: String,
    #[serde(default)]
    pub preset: Option<String>,
    #[serde(default)]
    pub download_originals: bool,
}

fn hero3() -> String {
    "hero3".into()
}

impl std::fmt::Debug for GoProConfig {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("GoProConfig")
            .field("model", &self.model)
            .finish_non_exhaustive()
    }
}

impl GoProConfig {
    pub fn from_yaml(value: serde_yaml_ng::Value) -> Result<Option<Self>, String> {
        let mut values = value
            .as_mapping()
            .cloned()
            .ok_or("gopro must be a mapping")?;
        if let Some(wifi) = values.remove(serde_yaml_ng::Value::String("wifi".into())) {
            let wifi = wifi.as_mapping().ok_or("gopro.wifi must be a mapping")?;
            if wifi.iter().any(|(key, value)| {
                !matches!(key.as_str(), Some("ssid" | "passphrase" | "target_host"))
                    || !value.is_string()
            }) {
                return Err(
                    "Invalid GoPro Wi-Fi provisioning configuration; values are redacted".into(),
                );
            }
        }
        let enabled = values
            .remove(serde_yaml_ng::Value::String("enabled".into()))
            .ok_or("gopro.enabled must be explicit")?
            .as_bool()
            .ok_or("gopro.enabled must be a boolean")?;
        if !enabled {
            // Validate disabled sections too, so typos cannot silently change behavior.
            if values
                .keys()
                .any(|key| {
                    !matches!(
                        key.as_str(),
                        Some("model" | "host" | "token" | "preset" | "download_originals")
                    )
                })
            {
                return Err("Unknown GoPro configuration option".into());
            }
            return Ok(None);
        }
        let config: Self = serde_yaml_ng::from_value(serde_yaml_ng::Value::Mapping(values))
            .map_err(|_| "Invalid GoPro configuration; values are redacted")?;
        if config.model != "hero3" {
            return Err("Only the hero3 camera adapter is supported".into());
        }
        if config.host.is_empty() || config.token.is_empty() {
            return Err("GoPro host and token must not be empty".into());
        }
        if config
            .preset
            .as_deref()
            .is_some_and(|preset| preset != "720p120")
        {
            return Err("Unsupported HERO3 preset".into());
        }
        Ok(Some(config))
    }

    pub async fn run(
        &self,
        operation: &str,
        directory: &Path,
        id: Uuid,
        progress: Option<&TaskContext>,
    ) -> Result<Value, String> {
        let mut command = Command::new("uv");
        command
            .args([
                "run",
                "python",
                "-m",
                "groundstation.gopro",
                operation,
                "--directory",
            ])
            .arg(directory)
            .arg("--experiment-id")
            .arg(id.to_string())
            .arg("--worker")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .kill_on_drop(true);
        let mut child = command
            .spawn()
            .map_err(|_| "Could not start GoPro host worker (uv)".to_owned())?;
        let mut input = child.stdin.take().expect("piped stdin");
        input
            .write_all(&serde_json::to_vec(self).expect("camera configuration serializes"))
            .await
            .map_err(|_| "Could not configure GoPro worker")?;
        input
            .shutdown()
            .await
            .map_err(|_| "Could not close GoPro worker input")?;
        drop(input);
        let stdout = child.stdout.take().expect("piped stdout");
        let timeout = match operation {
            "fetch" => 6 * 60 * 60,
            "status" => 10,
            _ => 90,
        };
        tokio::time::timeout(Duration::from_secs(timeout), async {
            let mut lines = BufReader::new(stdout).lines();
            let mut last = None;
            while let Some(line) = lines
                .next_line()
                .await
                .map_err(|_| "Could not read GoPro worker output")?
            {
                if line.len() > 1024 * 1024 {
                    return Err("GoPro worker response exceeded limit".into());
                }
                let value: Value =
                    serde_json::from_str(&line).map_err(|_| "Invalid GoPro worker response")?;
                if let Some(context) = progress {
                    context
                        .progress(
                            "Downloading originals",
                            value["received_bytes"].as_u64().unwrap_or(0),
                            value["total_bytes"].as_u64(),
                            true,
                        )
                        .await?;
                }
                last = Some(value);
            }
            let status = child
                .wait()
                .await
                .map_err(|_| "Could not wait for GoPro worker")?;
            let result = last.ok_or("GoPro worker returned no result")?;
            if !status.success() || result["state"] != "complete" {
                // Worker diagnostics are deliberately not echoed: credentials must never escape
                // even if an adapter encounters a raw HTTP exception.
                return Err(format!(
                    "GoPro {operation} failed; check camera reachability, SD card and run ownership"
                ));
            }
            Ok(result)
        })
        .await
        .map_err(|_| {
            format!("GoPro {operation} timed out; reconcile camera status before retrying")
        })?
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct GoProStatus {
    pub enabled: bool,
    pub model: Option<String>,
    pub state: String,
    pub error: Option<String>,
}

impl GoProStatus {
    pub fn new(config: Option<&GoProConfig>) -> Self {
        Self {
            enabled: config.is_some(),
            model: config.map(|config| config.model.clone()),
            state: if config.is_some() { "idle" } else { "disabled" }.into(),
            error: None,
        }
    }
}
