// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! MCAP Metadata records of a recording.

use mcap::{
    read::parse_record,
    records::{op, Metadata, MetadataIndex, Record},
    McapError, McapResult, Summary, MAGIC,
};

/// Metadata records called `name` in file order, from the summary's index when
/// it lists every Metadata record and from a scan of the file otherwise.
///
/// A record that is in the file as a whole but cannot be read is an error in
/// its place. One that is cut off by the end of the file is left out.
pub fn read(data: &[u8], summary: Option<&Summary>, name: &str) -> Vec<McapResult<Metadata>> {
    summary
        .and_then(|s| indexed(data, s, name))
        .unwrap_or_else(|| scanned(data, name))
}

fn indexed(data: &[u8], summary: &Summary, name: &str) -> Option<Vec<McapResult<Metadata>>> {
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
    Some(indexes.into_iter().map(|i| at_index(data, i)).collect())
}

fn at_index(data: &[u8], index: &MetadataIndex) -> McapResult<Metadata> {
    let record = usize::try_from(index.offset)
        .ok()
        .and_then(|offset| data.get(offset..))
        .and_then(split_record);
    match record {
        Some((op::METADATA, body, _)) => parse(body).and_then(|m| {
            (m.name == index.name)
                .then_some(m)
                .ok_or(McapError::BadIndex)
        }),
        _ => Err(McapError::BadIndex),
    }
}

fn scanned(data: &[u8], name: &str) -> Vec<McapResult<Metadata>> {
    let mut rest = data.strip_prefix(MAGIC).unwrap_or_default();
    let mut found = Vec::new();
    while let Some((opcode, body, after)) = split_record(rest) {
        if opcode == op::METADATA && has_name(body, name) {
            found.push(parse(body));
        }
        rest = after;
    }
    found
}

/// Opcode and body of the first record of `data`, and the data after it.
/// `None` when the record is cut off or its opcode is 0, which no record has.
fn split_record(data: &[u8]) -> Option<(u8, &[u8], &[u8])> {
    let (opcode, data) = data.split_first().filter(|(opcode, _)| **opcode != 0)?;
    let (length, data) = data.split_first_chunk()?;
    let length = usize::try_from(u64::from_le_bytes(*length)).ok()?;
    let (body, after) = data.split_at_checked(length)?;
    Some((*opcode, body, after))
}

/// Whether the body of a Metadata record starts with `name`.
fn has_name(body: &[u8], name: &str) -> bool {
    body.split_first_chunk().is_some_and(|(length, body)| {
        u32::from_le_bytes(*length) as usize == name.len() && body.starts_with(name.as_bytes())
    })
}

fn parse(body: &[u8]) -> McapResult<Metadata> {
    match parse_record(op::METADATA, body)? {
        Record::Metadata(metadata) => Ok(metadata),
        _ => Err(McapError::BadIndex),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{metadata, Recording, T0};

    fn values(records: Vec<McapResult<Metadata>>) -> Vec<Option<Metadata>> {
        records.into_iter().map(Result::ok).collect()
    }

    fn position(data: &[u8], bytes: &[u8]) -> usize {
        data.windows(bytes.len()).position(|w| w == bytes).unwrap()
    }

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
        let expected = ["1", "2"].map(|value| Some(metadata("a", &[("key", value)])));
        let data = recording().finish();
        let summary = Summary::read(&data).unwrap().unwrap();
        assert_eq!(values(indexed(&data, &summary, "a").unwrap()), expected);
        assert_eq!(values(read(&data, None, "a")), expected);
        assert_eq!(values(read(&recording().truncated(), None, "a")), expected);
        assert_eq!(values(read(&data, Some(&summary), "c")), []);
        assert_eq!(values(read(b"not a recording", None, "a")), []);
    }

    #[test]
    fn a_damaged_record_is_an_error_in_its_place() {
        let mut recording = Recording::new();
        recording.metadata(metadata("a", &[("key", "first")]));
        recording.metadata(metadata("a", &[("key", "second")]));
        let mut data = recording.finish();
        let summary = Summary::read(&data).unwrap();
        let at = position(&data, b"first");
        data[at] = 0xff;
        let expected = [None, Some(metadata("a", &[("key", "second")]))];
        assert_eq!(values(read(&data, None, "a")), expected);
        assert_eq!(values(read(&data, summary.as_ref(), "a")), expected);
    }

    #[test]
    fn a_record_that_is_not_the_indexed_one_is_an_error() {
        let mut recording = Recording::new();
        recording.metadata(metadata("name", &[]));
        let mut data = recording.finish();
        let summary = Summary::read(&data).unwrap();
        let at = position(&data, b"name");
        data[at] = b'g';
        assert_eq!(values(read(&data, summary.as_ref(), "name")), [None]);
    }

    #[test]
    fn a_file_cut_off_anywhere_has_the_records_before_the_cut() {
        let mut recording = Recording::new();
        recording.metadata(metadata("a", &[("key", "value")]));
        recording.json("/imu", T0, "{}");
        let data = recording.truncated();
        let end = position(&data, b"value") + b"value".len();
        for length in 0..=data.len() {
            let expected = usize::from(length >= end);
            let records = read(&data[..length], None, "a");
            assert_eq!(records.len(), expected, "{length}");
            assert!(records.iter().all(Result::is_ok), "{length}");
        }
        let zeros = [data, vec![0; 100]].concat();
        assert_eq!(read(&zeros, None, "a").len(), 1);
    }
}
