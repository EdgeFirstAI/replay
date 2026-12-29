// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! MCAP Metadata records of a recording.

use mcap::{
    read::{LinearReader, Options},
    records::{Metadata, Record},
    McapResult, Summary,
};

/// Metadata records called `name` in file order, from the summary's index when
/// it lists every Metadata record and from a scan of the file otherwise.
pub fn read(data: &[u8], summary: Option<&Summary>, name: &str) -> McapResult<Vec<Metadata>> {
    if let Some(records) = summary.and_then(|s| indexed(data, s, name)) {
        return Ok(records);
    }
    Ok(
        LinearReader::new_with_options(data, Options::IgnoreEndMagic.into())?
            .map_while(Result::ok)
            .filter_map(|record| match record {
                Record::Metadata(metadata) if metadata.name == name => Some(metadata),
                _ => None,
            })
            .collect(),
    )
}

fn indexed(data: &[u8], summary: &Summary, name: &str) -> Option<Vec<Metadata>> {
    let count = summary.stats.as_ref()?.metadata_count;
    if count as usize != summary.metadata_indexes.len() {
        return None;
    }
    let mut indexes: Vec<_> = summary
        .metadata_indexes
        .iter()
        .filter(|i| i.name == name)
        .collect();
    indexes.sort_by_key(|i| i.offset);
    indexes
        .into_iter()
        .map(|i| mcap::read::metadata(data, i).ok())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{metadata, Recording, T0};

    #[test]
    fn records_are_read_by_name_with_and_without_a_summary() {
        let recording = || {
            let mut recording = Recording::new();
            recording.metadata(metadata("a", &[("key", "1")]));
            recording.json("/imu", T0, "{}");
            recording.metadata(metadata("b", &[]));
            recording.metadata(metadata("a", &[("key", "2")]));
            recording
        };
        let expected = ["1", "2"].map(|value| metadata("a", &[("key", value)]));
        let data = recording().finish();
        let summary = Summary::read(&data).unwrap().unwrap();
        assert_eq!(indexed(&data, &summary, "a").unwrap(), expected);
        assert_eq!(read(&data, None, "a").unwrap(), expected);
        assert_eq!(read(&recording().truncated(), None, "a").unwrap(), expected);
        assert_eq!(read(&data, Some(&summary), "c").unwrap(), []);
    }
}
