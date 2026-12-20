//! YAML supplies service defaults; explicit CLI options take precedence.

use crate::Args;
use clap::{CommandFactory, FromArgMatches, parser::ValueSource};
use linkhub::experiment::GoProConfig;
use serde_yaml_ng::Value;
use std::{ffi::OsString, path::Path};

pub fn parse(
    arguments: Vec<OsString>,
) -> Result<(Args, Option<GoProConfig>), Box<dyn std::error::Error>> {
    let matches = Args::command().try_get_matches_from(&arguments)?;
    let Some(service) = matches.subcommand_matches("serve") else {
        return Ok((Args::from_arg_matches(&matches)?, None));
    };
    let Some(path) = service.get_one::<std::path::PathBuf>("config") else {
        return Ok((Args::from_arg_matches(&matches)?, None));
    };
    let bytes =
        std::fs::read(path).map_err(|error| format!("Read service configuration: {error}"))?;
    let document: Value = serde_yaml_ng::from_slice(&bytes).map_err(|error| {
        let location = error
            .location()
            .map(|location| format!(" at line {}, column {}", location.line(), location.column()))
            .unwrap_or_default();
        format!("Invalid service YAML{location}; configuration values are redacted")
    })?;
    let values = document
        .as_mapping()
        .ok_or("Service YAML must be a mapping")?;
    let command = Args::command();
    let definition = command.find_subcommand("serve").expect("serve command");
    let mut expanded = arguments.clone();
    let mut camera = None;
    for (key, value) in values {
        let key = key.as_str().ok_or("Service YAML keys must be strings")?;
        if key == "gopro" {
            camera = GoProConfig::from_yaml(value.clone())?;
            continue;
        }
        let long = key.replace('_', "-");
        let option = definition
            .get_arguments()
            .find(|argument| argument.get_long() == Some(long.as_str()))
            .filter(|argument| !matches!(argument.get_long(), Some("config" | "help")))
            .ok_or_else(|| format!("Unknown service configuration option: {key}"))?;
        if service.value_source(option.get_id().as_str()) == Some(ValueSource::CommandLine) {
            continue;
        }
        if value.is_null() {
            continue;
        }
        if !option.get_action().takes_values() {
            if value
                .as_bool()
                .ok_or_else(|| format!("{key} must be a boolean"))?
            {
                expanded.push(format!("--{long}").into());
            }
            continue;
        }
        let text = match value {
            Value::String(value) => value.clone(),
            Value::Number(value) => value.to_string(),
            _ => return Err(format!("{key} must be a scalar value").into()),
        };
        let text = if matches!(long.as_str(), "data-dir" | "static-dir" | "csv-map") {
            let value = Path::new(&text);
            if value.is_relative() {
                path.parent()
                    .unwrap_or_else(|| Path::new("."))
                    .join(value)
                    .into_os_string()
            } else {
                value.as_os_str().to_owned()
            }
        } else {
            text.into()
        };
        expanded.push(format!("--{long}").into());
        expanded.push(text);
    }
    let matches = Args::command().try_get_matches_from(expanded)?;
    Ok((Args::from_arg_matches(&matches)?, camera))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Command;

    #[test]
    fn yaml_sets_general_service_options_and_cli_overrides() {
        let temp = tempfile::tempdir().unwrap();
        let config = temp.path().join("service.yaml");
        std::fs::write(&config, "port: 9001\nlisten: 0.0.0.0\nno_cache: true\ndata_dir: runs\ngopro:\n  enabled: false\n").unwrap();
        let (args, camera) = parse(vec![
            "linkhub".into(),
            "serve".into(),
            "--config".into(),
            config.into_os_string(),
            "--port".into(),
            "9002".into(),
        ])
        .unwrap();
        match args.command {
            Command::Serve {
                port,
                listen,
                no_cache,
                data_dir,
                ..
            } => {
                assert_eq!(port, 9002);
                assert_eq!(listen, "0.0.0.0");
                assert!(no_cache);
                assert_eq!(data_dir, temp.path().join("runs"));
            }
            _ => panic!("serve expected"),
        }
        assert!(camera.is_none());
    }

    #[test]
    fn malformed_yaml_does_not_echo_secrets() {
        let temp = tempfile::tempdir().unwrap();
        let config = temp.path().join("service.yaml");
        std::fs::write(&config, "gopro:\n  token: [private-token\n").unwrap();
        let error = parse(vec![
            "linkhub".into(),
            "serve".into(),
            "--config".into(),
            config.into_os_string(),
        ])
        .unwrap_err()
        .to_string();
        assert!(!error.contains("private-token"));
    }

    #[test]
    fn shared_camera_yaml_accepts_provisioning_without_forwarding_wifi_secrets() {
        let value = serde_yaml_ng::from_str("enabled: true\nmodel: hero3\nhost: camera.local\ntoken: private-token\nwifi:\n  ssid: private-network\n  passphrase: private-key\n  target_host: camera.local\n").unwrap();
        let camera = GoProConfig::from_yaml(value).unwrap().unwrap();
        assert!(!camera.download_originals);
        let worker = serde_json::to_string(&camera).unwrap();
        assert!(!worker.contains("private-network"));
        assert!(!worker.contains("private-key"));
        let invalid = serde_yaml_ng::from_str("enabled: true\nhost: camera.local\ntoken: private-token\nwifi:\n  private-key: invalid\n").unwrap();
        let error = GoProConfig::from_yaml(invalid).unwrap_err();
        assert!(!error.contains("private-key"));
        assert!(!error.contains("private-token"));
    }
}
