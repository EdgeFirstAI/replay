// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Hostname in front of the topic names of a recording.

use crate::topics::without_host;
use mcap::{
    read::{LinearReader, Options},
    records::Record,
    Summary,
};
use std::{collections::HashSet, path::Path};

/// Name of the MCAP Metadata record found only in files whose topics were
/// recorded without a hostname.
const CLOCK_SYNC_METADATA: &str = "clock_sync";

/// Lengths of the numbers in the time of a recording's file name.
const TIME_DIGITS: [usize; 6] = [4, 2, 2, 2, 2, 2];

/// What the topic names of a recording start with.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RecordedHost {
    /// No hostname.
    None,
    /// This hostname.
    Found(String),
    /// This name, which may be a hostname.
    Possible(String),
}

/// Looks for a hostname in front of `topics`, the topics of all channels of
/// the recording at `path`.
///
/// The first segment that all topics share is a hostname when the file is
/// named after it. It is only a possible one when the file is not, or when
/// `is_known` tells that topics start with it. `is_bare` tells whether the
/// recording is known to have no hostnames.
pub fn find(
    path: &Path,
    topics: &HashSet<String>,
    is_known: impl Fn(&str) -> bool,
    is_bare: impl FnOnce() -> bool,
) -> RecordedHost {
    let file = file_host(path);
    let shared = shared_segment(topics);
    let host = match (shared, file) {
        (Some(shared), Some(file)) if shared == file && !is_known(shared) => {
            RecordedHost::Found(shared.to_owned())
        }
        (_, Some(file)) if topics.iter().any(|t| without_host(t, Some(file)).1) => {
            RecordedHost::Possible(file.to_owned())
        }
        (Some(shared), _) if !is_known(shared) => RecordedHost::Possible(shared.to_owned()),
        _ => RecordedHost::None,
    };
    if host != RecordedHost::None && is_bare() {
        return RecordedHost::None;
    }
    host
}

/// Hostname in a file name such as `unit_2026_05_04_10_20_30.mcap`. Anything
/// may follow the time.
fn file_host(path: &Path) -> Option<&str> {
    let name = path.file_name()?.to_str()?;
    name.match_indices('_')
        .map(|(at, _)| name.split_at(at))
        .find(|(host, time)| !host.is_empty() && starts_with_time(time))
        .map(|(host, _)| host)
}

fn starts_with_time(mut text: &str) -> bool {
    for digits in TIME_DIGITS {
        let Some(number) = text.strip_prefix('_') else {
            return false;
        };
        let count = number.bytes().take_while(u8::is_ascii_digit).count();
        if count != digits {
            return false;
        }
        text = &number[count..];
    }
    true
}

/// First segment of all topics, when it is the same and none ends with it.
fn shared_segment(topics: &HashSet<String>) -> Option<&str> {
    let mut segments = topics.iter().map(|topic| {
        let (first, _) = crate::topics::relative(topic).split_once('/')?;
        Some(first).filter(|first| !first.is_empty())
    });
    let first = segments.next()??;
    segments.all(|s| s == Some(first)).then_some(first)
}

/// Whether the recording has a record that is only written when topics are
/// recorded without a hostname.
pub fn is_bare(data: &[u8], summary: Option<&Summary>) -> bool {
    if let Some(summary) = summary {
        let count = summary.stats.as_ref().map(|s| s.metadata_count as usize);
        if count == Some(summary.metadata_indexes.len()) {
            return summary
                .metadata_indexes
                .iter()
                .any(|i| i.name == CLOCK_SYNC_METADATA);
        }
    }
    LinearReader::new_with_options(data, Options::IgnoreEndMagic.into()).is_ok_and(|records| {
        records
            .map_while(Result::ok)
            .any(|r| matches!(r, Record::Metadata(m) if m.name == CLOCK_SYNC_METADATA))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        services::ServiceHandler,
        testing::{Recording, T0},
        topics::COMMAND_TOPICS,
    };
    use mcap::records::Metadata;

    const FILE: &str = "/data/unit-7_2026_05_04_10_20_30.mcap";

    fn topics(names: &[&str]) -> HashSet<String> {
        names.iter().map(|n| n.to_string()).collect()
    }

    fn find_in(path: &str, names: &[&str]) -> RecordedHost {
        let services = ServiceHandler::new();
        let known = |segment: &str| services.is_known(segment);
        find(Path::new(path), &topics(names), known, || false)
    }

    #[test]
    fn a_hostname_that_names_the_file_is_found() {
        let names = ["/unit-7/camera/h264", "/unit-7/imu", "/unit-7/tf"];
        let found = RecordedHost::Found("unit-7".into());
        assert_eq!(find_in(FILE, &names), found);
        assert_eq!(
            find_in("unit-7_2026_05_04_10_20_30-part.mcap", &names),
            found
        );
        assert_eq!(find_in(FILE, &["unit-7/imu"]), found);
        assert_eq!(find_in(FILE, &["/unit-7/robot/cmd_vel"]), found);
    }

    #[test]
    fn a_name_that_the_file_does_not_confirm_is_only_possible() {
        let names = ["/unit-7/camera/h264", "/unit-7/imu"];
        for path in [
            "drive.mcap",
            "unit-8_2026_05_04_10_20_30.mcap",
            "unit-7_2026.mcap",
            "",
        ] {
            assert_eq!(
                find_in(path, &names),
                RecordedHost::Possible("unit-7".into()),
                "{path}"
            );
        }
    }

    #[test]
    fn a_hostname_on_some_of_the_topics_is_only_possible() {
        for other in ["/imu", "/unit-8/imu", "/unit-7"] {
            assert_eq!(
                find_in(FILE, &["/unit-7/camera/h264", other]),
                RecordedHost::Possible("unit-7".into()),
                "{other}"
            );
        }
    }

    #[test]
    fn the_first_segment_of_a_known_topic_is_not_a_hostname() {
        let services = ServiceHandler::new();
        for topic in services.topics().chain(COMMAND_TOPICS) {
            let first = topic.split('/').next().unwrap();
            let names = [format!("/{first}/a"), format!("/{first}/b")];
            let names = names.each_ref().map(String::as_str);
            assert_eq!(find_in(FILE, &names), RecordedHost::None, "{first}");
            assert_eq!(
                find_in(&format!("{first}_2026_05_04_10_20_30.mcap"), &names),
                RecordedHost::Possible(first.into()),
                "{first}"
            );
        }
    }

    #[test]
    fn names_without_a_hostname_have_none() {
        for names in [
            &["/camera/h264", "/imu", "/tf"][..],
            &["/imu"],
            &["/cmd_vel", "/safety_stop"],
            &["/costmap/map", "/costmap/obstacles/dynamic"],
            &["/gripper/state", "/arm/state"],
            &["//imu"],
            &[],
        ] {
            assert_eq!(find_in(FILE, names), RecordedHost::None, "{names:?}");
        }
    }

    #[test]
    fn a_recording_without_hostnames_has_none() {
        let names = topics(&["/unit-7/state"]);
        let host = find(Path::new(FILE), &names, |_| false, || true);
        assert_eq!(host, RecordedHost::None);
    }

    #[test]
    fn a_recording_without_hostnames_is_known_by_its_metadata() {
        for name in [CLOCK_SYNC_METADATA, "other"] {
            let recording = || {
                let mut recording = Recording::new();
                recording.metadata(Metadata {
                    name: name.into(),
                    metadata: Default::default(),
                });
                recording.json("/unit-7/state", T0, "{}");
                recording
            };
            let expected = name == CLOCK_SYNC_METADATA;
            let data = recording().finish();
            let summary = Summary::read(&data).unwrap();
            assert_eq!(is_bare(&data, summary.as_ref()), expected);
            assert_eq!(is_bare(&recording().truncated(), None), expected);
        }
    }

    #[test]
    fn the_file_name_gives_the_hostname_before_the_time() {
        for (path, host) in [
            (FILE, Some("unit-7")),
            ("a_b_2026_05_04_10_20_30.mcap", Some("a_b")),
            ("_2026_05_04_10_20_30.mcap", None),
            ("unit-7_2026_05_04.mcap", None),
            ("unit-7_2026_05_04_10_20_301.mcap", None),
            ("unit-7.mcap", None),
        ] {
            assert_eq!(file_host(Path::new(path)), host, "{path}");
        }
    }
}
