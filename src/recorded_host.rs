// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Host that made a recording, and its name in front of the recorded topics.

use crate::{metadata, topics::relative};
use mcap::{records::Metadata, McapResult, Summary};
use std::collections::HashSet;

/// Name of the MCAP Metadata record that describes the recording host.
const RECORDING_HOST_METADATA: &str = "recording_host";

/// The host that made a recording.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordingHost {
    pub hostname: String,
    /// First segment that the host added to the recorded topics, if any.
    pub prefix: Option<String>,
}

impl RecordingHost {
    /// Reads the host of a recording, or `None` when the file does not name it.
    ///
    /// # Errors
    ///
    /// When its records cannot be read, are malformed or differ.
    pub fn read(data: &[u8], summary: Option<&Summary>) -> Result<Option<Self>, String> {
        let records = metadata::read(data, summary, RECORDING_HOST_METADATA)
            .into_iter()
            .collect::<McapResult<Vec<_>>>()
            .map_err(|e| format!("the {RECORDING_HOST_METADATA} record could not be read: {e}"))?;
        let mut host = None;
        for record in &records {
            let read = Self::from_metadata(record)?;
            match &host {
                None => host = Some(read),
                Some(host) if *host == read => {}
                Some(_) => {
                    return Err(format!(
                        "the {RECORDING_HOST_METADATA} records differ: {records:?}"
                    ));
                }
            }
        }
        Ok(host)
    }

    fn from_metadata(record: &Metadata) -> Result<Self, String> {
        let value = |key: &str| {
            record
                .metadata
                .get(key)
                .ok_or_else(|| format!("the {RECORDING_HOST_METADATA} record has no {key}"))
        };
        let hostname = value("hostname")?.clone();
        if hostname.is_empty() {
            return Err(format!(
                "the {RECORDING_HOST_METADATA} record has an empty hostname"
            ));
        }
        let topic_prefix = value("topic_prefix")?;
        let prefix = match topic_prefix.strip_prefix('/') {
            None if topic_prefix.is_empty() => None,
            Some(segment) if !segment.is_empty() && !segment.contains('/') => {
                Some(segment.to_owned())
            }
            _ => {
                return Err(format!(
                    "the topic_prefix {topic_prefix:?} of the {RECORDING_HOST_METADATA} record \
                     is neither empty nor \"/\" followed by one name"
                ));
            }
        };
        if prefix.as_ref().is_some_and(|prefix| *prefix != hostname) {
            return Err(format!(
                "the topic_prefix {topic_prefix:?} of the {RECORDING_HOST_METADATA} record \
                 does not match its hostname {hostname:?}"
            ));
        }
        Ok(Self { hostname, prefix })
    }
}

/// First segment that all `topics` have in front of a name, unless `is_known`
/// tells that known topics start with it.
pub fn shared_segment(topics: &HashSet<String>, is_known: impl Fn(&str) -> bool) -> Option<&str> {
    let mut segments = topics.iter().map(|topic| {
        let (first, _) = relative(topic).split_once('/')?;
        Some(first).filter(|first| !first.is_empty())
    });
    let first = segments.next()??;
    (segments.all(|s| s == Some(first)) && !is_known(first)).then_some(first)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        services::ServiceHandler,
        testing::{recording_host, Recording, T0},
        topics::COMMAND_TOPICS,
    };

    fn read(records: &[Metadata]) -> Result<Option<RecordingHost>, String> {
        let recording = || {
            let mut recording = Recording::new();
            for record in records {
                recording.metadata(record.clone());
            }
            recording.json("/imu", T0, "{}");
            recording
        };
        let data = recording().finish();
        let summary = Summary::read(&data).unwrap();
        let host = RecordingHost::read(&data, summary.as_ref());
        assert_eq!(RecordingHost::read(&recording().truncated(), None), host);
        host
    }

    fn host(prefix: Option<&str>) -> RecordingHost {
        RecordingHost {
            hostname: "unit-7".into(),
            prefix: prefix.map(str::to_owned),
        }
    }

    fn shared(names: &[&str]) -> Option<String> {
        let services = ServiceHandler::new();
        let topics = names.iter().map(|n| n.to_string()).collect();
        shared_segment(&topics, |segment| services.is_known(segment)).map(str::to_owned)
    }

    #[test]
    fn the_host_is_read_from_its_record() {
        assert_eq!(read(&[]), Ok(None));
        let bare = recording_host("unit-7", "");
        assert_eq!(read(std::slice::from_ref(&bare)), Ok(Some(host(None))));
        let prefixed = recording_host("unit-7", "/unit-7");
        assert_eq!(read(&[prefixed]), Ok(Some(host(Some("unit-7")))));
        let mut extended = bare.clone();
        extended.metadata.insert("other".into(), "1".into());
        assert_eq!(read(&[bare, extended]), Ok(Some(host(None))));
    }

    #[test]
    fn records_that_differ_are_an_error() {
        for (hostname, prefix) in [("unit-7", "/unit-7"), ("unit-8", "")] {
            let error = read(&[
                recording_host("unit-7", ""),
                recording_host(hostname, prefix),
            ]);
            assert!(error.unwrap_err().contains("differ"));
        }
    }

    #[test]
    fn a_malformed_record_is_an_error() {
        for prefix in [
            "unit-7",
            "/",
            "//",
            "/unit-7/",
            "//unit-7",
            "/unit-7/a",
            " ",
        ] {
            let error = read(&[recording_host("unit-7", prefix)]).unwrap_err();
            assert!(error.contains("neither empty"), "{prefix}: {error}");
        }
        for prefix in ["/unit-8", "/Unit-7"] {
            let error = read(&[recording_host("unit-7", prefix)]).unwrap_err();
            assert!(error.contains("does not match"), "{prefix}: {error}");
        }
        let error = read(&[recording_host("", "")]).unwrap_err();
        assert!(error.contains("empty hostname"), "{error}");
        for key in ["hostname", "topic_prefix"] {
            let mut record = recording_host("unit-7", "");
            record.metadata.remove(key);
            let error = read(&[record]).unwrap_err();
            assert!(error.ends_with(&format!("has no {key}")), "{error}");
        }
    }

    #[test]
    fn a_segment_shared_by_all_topics_is_reported() {
        let names = ["/unit-7/camera/h264", "/unit-7/imu", "unit-7/tf"];
        assert_eq!(shared(&names).as_deref(), Some("unit-7"));
        for other in ["/imu", "/unit-8/imu", "/Unit-7/imu", "/unit-7", "//imu"] {
            assert_eq!(shared(&["/unit-7/camera/h264", other]), None, "{other}");
        }
        assert_eq!(shared(&["/imu"]), None);
        assert_eq!(shared(&[]), None);
    }

    #[test]
    fn the_first_segment_of_a_known_topic_is_not_reported() {
        let services = ServiceHandler::new();
        for topic in services.topics().chain(COMMAND_TOPICS) {
            let first = topic.split('/').next().unwrap();
            assert_eq!(shared(&[&format!("/{first}/a")]), None, "{first}");
        }
    }
}
