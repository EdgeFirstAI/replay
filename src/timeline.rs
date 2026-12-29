// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Playback time of each recorded message.

use crate::topics::{relative, CLOCK_STEP_TOPIC};
use log::warn;
use mcap::{
    read::{LinearReader, Options},
    records::{Metadata, Record},
    McapResult, MessageStream, Summary,
};
use std::collections::HashMap;

/// Name of the MCAP Metadata record that describes one clock step.
const CLOCK_STEP_METADATA: &str = "clock_step";

/// A gap longer than this many typical intervals is shortened to one.
const LONG_GAP: i128 = 10;

/// Most clock steps between two messages that follow each other in the file.
const MAX_STEPS: usize = 8;

/// A gap of at most this many nanoseconds is never shortened.
const SHORTEST_LONG_GAP: i128 = 0;

/// A discontinuous change of the recorder's clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockStep {
    /// Log time at the step on the clock before it, in nanoseconds.
    pub before: u64,
    /// Log time at the step on the clock after it, in nanoseconds.
    pub after: u64,
    /// Signed size of the step in nanoseconds.
    pub step: i64,
}

impl ClockStep {
    fn from_metadata(record: &Metadata) -> Option<Self> {
        if record.name != CLOCK_STEP_METADATA {
            return None;
        }
        let step = (|| {
            Some(Self {
                before: record.metadata.get("log_time_before")?.parse().ok()?,
                after: record.metadata.get("log_time_after")?.parse().ok()?,
                step: record.metadata.get("step_ns")?.parse().ok()?,
            })
        })();
        if step.is_none() {
            warn!("Ignoring malformed clock_step record: {record:?}");
        }
        step
    }

    /// Whether a message logged at `log_time` can have come before this step.
    fn allows_before(&self, log_time: u64) -> bool {
        if self.step >= 0 {
            log_time < self.before.saturating_add(self.half())
        } else {
            log_time <= self.before
        }
    }

    /// Whether a message logged at `log_time` can have come after this step.
    fn allows_after(&self, log_time: u64) -> bool {
        if self.step >= 0 {
            log_time >= self.before.saturating_add(self.half())
        } else {
            log_time >= self.after.saturating_sub(self.half())
        }
    }

    fn half(&self) -> u64 {
        self.step.unsigned_abs() / 2
    }
}

/// Log time and topic of a message. The topic is `None` for messages that do
/// not take part in the timeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Entry {
    topic: Option<u16>,
    log_time: u64,
    published: bool,
}

/// Playback time of every message, by position in the file.
#[derive(Debug, Default)]
pub struct Timeline {
    play: Vec<i128>,
    /// Earliest playback time of the published messages from each position on.
    earliest: Vec<i128>,
}

impl Timeline {
    /// Builds the timeline of a recording. Recorded clock steps are taken out,
    /// and each remaining pause longer than about ten typical intervals of the
    /// topic that ends it is shortened to one interval. `published` tells
    /// whether the messages of a topic are sent.
    pub fn read(
        data: &[u8],
        summary: Option<&Summary>,
        published: impl Fn(&str) -> bool,
    ) -> McapResult<Self> {
        let entries = match summary.and_then(|s| indexed_entries(data, s, &published)) {
            Some(entries) => entries,
            None => streamed_entries(data, &published)?,
        };
        Ok(Self::new(&entries, &clock_steps(data, summary)?))
    }

    fn new(entries: &[Entry], steps: &[ClockStep]) -> Self {
        let mut play = continuous_times(entries, steps);
        shorten_long_gaps(entries, &mut play);
        keep_topic_order(entries, &mut play);
        let mut earliest: Vec<i128> = entries
            .iter()
            .zip(&play)
            .rev()
            .scan(i128::MAX, |earliest, (entry, time)| {
                if entry.published {
                    *earliest = (*earliest).min(*time);
                }
                Some(*earliest)
            })
            .collect();
        earliest.reverse();
        Self { play, earliest }
    }

    /// Playback time of the message at position `index` in nanoseconds, on a
    /// clock that all messages share.
    pub fn due(&self, index: usize) -> i128 {
        self.play.get(index).copied().unwrap_or(i128::MIN)
    }

    /// Earliest playback time of the published messages at position `index`
    /// and after it.
    pub fn earliest_from(&self, index: usize) -> i128 {
        self.earliest.get(index).copied().unwrap_or(i128::MAX)
    }

    /// Nanoseconds from the message at position `first` to the one at
    /// position `index`, or 0 when it is not later.
    pub fn offset(&self, first: usize, index: usize) -> u64 {
        match (self.play.get(first), self.play.get(index)) {
            (Some(first), Some(at)) => u64::try_from((at - first).max(0)).unwrap_or(u64::MAX),
            _ => 0,
        }
    }
}

/// Log times on the recorder's clock as it ran before the first step.
fn continuous_times(entries: &[Entry], steps: &[ClockStep]) -> Vec<i128> {
    let mut clock = Clock::new(steps);
    let mut previous: HashMap<u16, i128> = HashMap::new();
    let mut latest = None;
    entries
        .iter()
        .map(|entry| {
            let previous_on_topic = entry.topic.and_then(|id| previous.get(&id).copied());
            let time = clock.time(entry.log_time, latest, previous_on_topic);
            if let Some(id) = entry.topic {
                previous.insert(id, time);
                latest = Some(time);
            }
            time
        })
        .collect()
}

/// The recorder's clock with its steps.
struct Clock<'a> {
    steps: &'a [ClockStep],
    /// Sum of the steps before each number of steps.
    total: Vec<i128>,
    /// Number of steps before the last message.
    passed: usize,
}

impl<'a> Clock<'a> {
    fn new(steps: &'a [ClockStep]) -> Self {
        let mut sum = 0;
        let sums = steps.iter().map(|step| {
            sum += i128::from(step.step);
            sum
        });
        Self {
            steps,
            total: std::iter::once(0).chain(sums).collect(),
            passed: 0,
        }
    }

    /// Continuous time of a message logged at `log_time`. `latest` is the
    /// time of the message before it in the file, and `previous` that of the
    /// one before it on its topic.
    ///
    /// Of the numbers of steps that its log time allows, up to [`MAX_STEPS`]
    /// away from that of the last message, it takes the one that places the
    /// message closest to `latest` and not before `previous`.
    fn time(&mut self, log_time: u64, latest: Option<i128>, previous: Option<i128>) -> i128 {
        let first = self.passed.saturating_sub(MAX_STEPS);
        let last = (self.passed + MAX_STEPS).min(self.steps.len());
        let time = |count: usize| i128::from(log_time) - self.total[count];
        let passed = (first..=last)
            .filter(|count| {
                let after_last = count
                    .checked_sub(1)
                    .is_none_or(|i| self.steps[i].allows_after(log_time));
                let before_next = self
                    .steps
                    .get(*count)
                    .is_none_or(|step| step.allows_before(log_time));
                after_last && before_next
            })
            .min_by_key(|count| {
                let distance = latest.map_or(0, |latest| (time(*count) - latest).abs());
                let back = previous.map_or(0, |previous| (previous - time(*count)).max(0));
                (distance + back, count.abs_diff(self.passed))
            });
        self.passed = passed.unwrap_or(self.passed);
        i128::from(log_time) - self.total[self.passed]
    }
}

/// Playback order of the messages that take part in the timeline.
fn by_time(entries: &[Entry], times: &[i128]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..entries.len())
        .filter(|i| entries[*i].topic.is_some())
        .collect();
    order.sort_by_key(|i| times[*i]);
    order
}

/// Median gap between the messages of each topic, with the messages in the
/// order `order`.
fn typical_intervals(entries: &[Entry], times: &[i128], order: &[usize]) -> HashMap<u16, i128> {
    let mut previous: HashMap<u16, i128> = HashMap::new();
    let mut gaps: HashMap<u16, Vec<i128>> = HashMap::new();
    for i in order {
        let Some(id) = entries[*i].topic else {
            continue;
        };
        let time = times[*i];
        if let Some(previous) = previous.insert(id, time) {
            gaps.entry(id).or_default().push(time - previous);
        }
    }
    gaps.into_iter()
        .filter_map(|(id, mut gaps)| {
            let middle = gaps.len() / 2;
            let median = *gaps.select_nth_unstable(middle).1;
            (median > 0).then_some((id, median))
        })
        .collect()
}

/// Shortens the long gaps of `times`. A topic without a typical interval uses
/// the longest one of the other topics.
fn shorten_long_gaps(entries: &[Entry], times: &mut [i128]) {
    let order = by_time(entries, times);
    let typical = typical_intervals(entries, times, &order);
    let longest = typical.values().max().copied();

    let mut previous = None;
    let mut removed = 0;
    for i in order {
        let time = times[i];
        let interval = entries[i]
            .topic
            .and_then(|id| typical.get(&id).copied())
            .or(longest);
        if let (Some(previous), Some(interval)) = (previous, interval) {
            let gap = time - previous;
            if gap > SHORTEST_LONG_GAP.max(LONG_GAP * interval) {
                removed += gap - interval;
            }
        }
        previous = Some(time);
        times[i] = time - removed;
    }
}

/// Moves each message that is earlier than the one before it on its topic to
/// the latest time of the messages before it in the file.
fn keep_topic_order(entries: &[Entry], times: &mut [i128]) {
    let mut previous: HashMap<u16, i128> = HashMap::new();
    let mut latest = i128::MIN;
    for (entry, time) in entries.iter().zip(times) {
        let Some(id) = entry.topic else { continue };
        if previous.get(&id).is_some_and(|previous| *time < *previous) {
            *time = latest;
        }
        previous.insert(id, *time);
        latest = latest.max(*time);
    }
}

/// Numbers topics in the order they are first seen.
#[derive(Default)]
struct TopicIds(HashMap<String, u16>);

impl TopicIds {
    fn id(&mut self, topic: &str) -> Option<u16> {
        if relative(topic) == CLOCK_STEP_TOPIC {
            return None;
        }
        if let Some(id) = self.0.get(topic) {
            return Some(*id);
        }
        let id = u16::try_from(self.0.len()).ok()?;
        self.0.insert(topic.to_owned(), id);
        Some(id)
    }
}

/// Entries in file order from the message indexes, or `None` when they do not
/// cover the whole file.
fn indexed_entries(
    data: &[u8],
    summary: &Summary,
    published: impl Fn(&str) -> bool,
) -> Option<Vec<Entry>> {
    let expected = summary.stats.as_ref()?.message_count;
    let mut chunks: Vec<_> = summary.chunk_indexes.iter().collect();
    chunks.sort_by_key(|c| c.chunk_start_offset);

    let mut ids = TopicIds::default();
    let mut entries = Vec::new();
    for chunk in chunks {
        if chunk.message_index_offsets.is_empty() {
            continue;
        }
        let mut messages = Vec::new();
        for (channel, records) in summary.read_message_indexes(data, chunk).ok()? {
            let topic = ids.id(&channel.topic);
            let published = published(&channel.topic);
            messages.extend(records.into_iter().map(|r| {
                let entry = Entry {
                    topic,
                    log_time: r.log_time,
                    published,
                };
                (r.offset, entry)
            }));
        }
        messages.sort_by_key(|(offset, _)| *offset);
        entries.extend(messages.into_iter().map(|(_, entry)| entry));
    }
    (entries.len() as u64 == expected).then_some(entries)
}

/// Entries in file order from the messages themselves.
fn streamed_entries(data: &[u8], published: impl Fn(&str) -> bool) -> McapResult<Vec<Entry>> {
    let mut ids = TopicIds::default();
    Ok(
        MessageStream::new_with_options(data, Options::IgnoreEndMagic.into())?
            .filter_map(Result::ok)
            .map(|m| Entry {
                topic: ids.id(&m.channel.topic),
                log_time: m.log_time,
                published: published(&m.channel.topic),
            })
            .collect(),
    )
}

/// Clock steps in file order, from the summary's index when it lists every
/// Metadata record and from a scan of the file otherwise.
fn clock_steps(data: &[u8], summary: Option<&Summary>) -> McapResult<Vec<ClockStep>> {
    if let Some(steps) = summary.and_then(|s| indexed_clock_steps(data, s)) {
        return Ok(steps);
    }
    Ok(
        LinearReader::new_with_options(data, Options::IgnoreEndMagic.into())?
            .map_while(Result::ok)
            .filter_map(|record| match record {
                Record::Metadata(metadata) => ClockStep::from_metadata(&metadata),
                _ => None,
            })
            .collect(),
    )
}

fn indexed_clock_steps(data: &[u8], summary: &Summary) -> Option<Vec<ClockStep>> {
    let count = summary.stats.as_ref()?.metadata_count;
    if count as usize != summary.metadata_indexes.len() {
        return None;
    }
    let mut indexes: Vec<_> = summary
        .metadata_indexes
        .iter()
        .filter(|i| i.name == CLOCK_STEP_METADATA)
        .collect();
    indexes.sort_by_key(|i| i.offset);
    indexes
        .into_iter()
        .map(|i| mcap::read::metadata(data, i).ok())
        .collect::<Option<Vec<_>>>()
        .map(|records| {
            records
                .iter()
                .filter_map(ClockStep::from_metadata)
                .collect()
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{clock_step_metadata, Recording, MS, SEC, T0};

    fn entries(messages: &[(u16, u64)]) -> Vec<Entry> {
        messages
            .iter()
            .map(|(topic, log_time)| Entry {
                topic: Some(*topic),
                log_time: *log_time,
                published: true,
            })
            .collect()
    }

    fn regular(topic: u16, start: u64, interval: u64, count: u64) -> Vec<(u16, u64)> {
        (0..count).map(|i| (topic, start + i * interval)).collect()
    }

    fn offsets(timeline: &Timeline) -> Vec<u64> {
        (0..timeline.play.len())
            .map(|i| timeline.offset(0, i))
            .collect()
    }

    fn step(before: u64, step: i64) -> ClockStep {
        ClockStep {
            before,
            after: before.checked_add_signed(step).unwrap(),
            step,
        }
    }

    #[test]
    fn regular_messages_keep_their_gaps() {
        let t = Timeline::new(&entries(&regular(0, T0, 100 * MS, 5)), &[]);
        assert_eq!(offsets(&t), [0, 100 * MS, 200 * MS, 300 * MS, 400 * MS]);
    }

    #[test]
    fn a_message_before_the_first_is_due_at_once() {
        let messages = [(0, T0), (1, T0 - 38_000), (0, T0 + 100 * MS)];
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(offsets(&t), [0, 0, 100 * MS]);
    }

    #[test]
    fn extreme_log_times_do_not_overflow() {
        let t = Timeline::new(&entries(&[(0, u64::MAX), (1, 0), (2, u64::MAX)]), &[]);
        assert_eq!(offsets(&t), [0, 0, 0]);
        let t = Timeline::new(&entries(&[(0, 0), (1, u64::MAX)]), &[]);
        assert_eq!(offsets(&t), [0, u64::MAX]);
        assert_eq!(t.offset(0, 7), 0);
    }

    #[test]
    fn the_typical_interval_is_the_median_gap() {
        let messages = entries(&[
            (0, T0),
            (0, T0 + 100 * MS),
            (0, T0 + 200 * MS),
            (0, T0 + 300 * MS),
            (0, T0 + 3600 * SEC),
            (1, T0),
        ]);
        let times: Vec<_> = messages.iter().map(|e| i128::from(e.log_time)).collect();
        let typical = typical_intervals(&messages, &times, &by_time(&messages, &times));
        assert_eq!(typical.get(&0), Some(&i128::from(100 * MS)));
        assert_eq!(typical.get(&1), None);
    }

    #[test]
    fn a_gap_of_ten_intervals_is_kept_and_a_longer_one_is_shortened() {
        let mut messages = regular(0, T0, 100 * MS, 5);
        let last = T0 + 400 * MS;
        messages.push((0, last + 1000 * MS));
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(t.offset(0, 5), 1400 * MS);

        messages[5].1 = last + 1001 * MS;
        messages.push((0, last + 1101 * MS));
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(t.offset(0, 5), 500 * MS);
        assert_eq!(t.offset(0, 6), 600 * MS);
    }

    #[test]
    fn a_slow_topic_keeps_its_gaps_beside_a_fast_one() {
        let mut messages = regular(0, T0, 10 * MS, 20);
        messages.extend(regular(1, T0 + 190 * MS, SEC, 4));
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(t.offset(0, 23), 3190 * MS);
    }

    #[test]
    fn messages_written_late_do_not_shorten_the_playback() {
        let mut messages = regular(0, T0, 10 * MS, 50);
        messages.push((1, T0 + 1500 * MS));
        messages.extend(regular(0, T0 + 500 * MS, 10 * MS, 100));
        messages.push((1, T0 + 1510 * MS));
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(t.offset(0, 50), 1500 * MS);
        assert_eq!(t.offset(0, 51), 500 * MS);
        assert_eq!(t.offset(0, 151), 1510 * MS);
    }

    #[test]
    fn an_unrecorded_step_before_a_single_message_topic_is_shortened() {
        let mut messages = regular(0, T0, 100 * MS, 5);
        messages.push((1, T0 + 86_400 * SEC));
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(t.offset(0, 5), 500 * MS);
    }

    #[test]
    fn a_recorded_forward_step_is_taken_out_exactly() {
        let size = 5 * SEC;
        let mut messages = regular(0, T0, SEC, 4);
        messages.extend(regular(0, T0 + 4 * SEC + size, SEC, 3));
        let t = Timeline::new(&entries(&messages), &[step(T0 + 3500 * MS, size as i64)]);
        assert_eq!(offsets(&t), (0..7).map(|i| i * SEC).collect::<Vec<_>>());
    }

    #[test]
    fn a_recorded_backward_step_is_taken_out_exactly() {
        let size = 60 * SEC;
        let mut messages = regular(0, T0, 100 * MS, 10);
        messages.extend(regular(0, T0 + 1000 * MS - size, 100 * MS, 700));
        let t = Timeline::new(&entries(&messages), &[step(T0 + 950 * MS, -(size as i64))]);
        assert_eq!(
            offsets(&t),
            (0..710).map(|i| i * 100 * MS).collect::<Vec<_>>()
        );
    }

    #[test]
    fn messages_written_after_a_step_but_logged_before_it_keep_their_time() {
        for size in [3600 * SEC as i64, -3600 * SEC as i64] {
            let shifted = |t: u64| t.checked_add_signed(size).unwrap();
            let messages = [
                (0, T0),
                (1, T0 + 10 * MS),
                (0, T0 + 100 * MS),
                (0, shifted(T0 + 200 * MS)),
                (1, T0 + 110 * MS),
                (1, shifted(T0 + 210 * MS)),
                (0, shifted(T0 + 300 * MS)),
            ];
            let t = Timeline::new(&entries(&messages), &[step(T0 + 150 * MS, size)]);
            assert_eq!(
                offsets(&t),
                [0, 10, 100, 200, 110, 210, 300].map(|ms| ms * MS),
                "step of {size} ns"
            );
        }
    }

    #[test]
    fn a_topic_first_written_late_after_a_step_keeps_its_time() {
        for size in [3600 * SEC as i64, -3600 * SEC as i64] {
            let shifted = |t: u64| t.checked_add_signed(size).unwrap();
            let mut messages = regular(0, T0, 100 * MS, 10);
            messages.push((0, shifted(T0 + 1000 * MS)));
            messages.push((1, T0 + 940 * MS));
            messages.extend(regular(0, shifted(T0 + 1100 * MS), 100 * MS, 99));
            messages.push((1, shifted(T0 + 10_940 * MS)));
            let t = Timeline::new(&entries(&messages), &[step(T0 + 950 * MS, size)]);
            let mut expected: Vec<_> = (0..=10).map(|i| i * 100 * MS).collect();
            expected.push(940 * MS);
            expected.extend((11..110).map(|i| i * 100 * MS));
            expected.push(10_940 * MS);
            assert_eq!(offsets(&t), expected, "step of {size} ns");
        }
    }

    #[test]
    fn a_topic_that_is_first_after_a_step_keeps_its_time() {
        for size in [3600 * SEC as i64, -3600 * SEC as i64] {
            let shifted = |t: u64| t.checked_add_signed(size).unwrap();
            let mut messages = regular(0, T0, 100 * MS, 10);
            messages.extend(regular(1, shifted(T0 + 1000 * MS), 100 * MS, 5));
            messages.extend(regular(0, shifted(T0 + 1500 * MS), 100 * MS, 5));
            let t = Timeline::new(&entries(&messages), &[step(T0 + 950 * MS, size)]);
            assert_eq!(
                offsets(&t),
                (0..20).map(|i| i * 100 * MS).collect::<Vec<_>>(),
                "step of {size} ns"
            );
        }
    }

    #[test]
    fn a_step_long_after_a_topic_starts_does_not_move_it() {
        let size = 5 * SEC as i64;
        let mut messages = regular(0, T0, SEC, 5);
        messages.extend(regular(1, T0 + 9 * SEC, SEC, 5));
        messages.extend(regular(0, T0 + 105 * SEC, SEC, 5));
        let t = Timeline::new(&entries(&messages), &[step(T0 + 99 * SEC, size)]);
        assert_eq!(t.offset(0, 5), 9 * SEC);
    }

    #[test]
    fn two_steps_back_are_each_taken_out_where_they_happened() {
        let back = |t: u64, seconds: u64| t - seconds * SEC;
        let mut messages = regular(0, T0, 100 * MS, 10);
        messages.extend(regular(0, back(T0 + SEC, 10), 100 * MS, 50));
        messages.extend(regular(0, back(T0 + 6 * SEC, 20), 100 * MS, 50));
        let steps = [
            step(T0 + 950 * MS, -10 * SEC as i64),
            step(back(T0 + 5950 * MS, 10), -10 * SEC as i64),
        ];
        let t = Timeline::new(&entries(&messages), &steps);
        assert_eq!(
            offsets(&t),
            (0..110).map(|i| i * 100 * MS).collect::<Vec<_>>()
        );
    }

    #[test]
    fn steps_back_of_little_more_than_a_second_are_taken_out() {
        for size in [1001 * MS, 1400 * MS, 2500 * MS] {
            let mut messages = regular(0, T0, 100 * MS, 10);
            messages.extend(regular(0, T0 + 1000 * MS - size, 100 * MS, 50));
            let step = step(T0 + 999 * MS, -(size as i64));
            let t = Timeline::new(&entries(&messages), &[step]);
            assert_eq!(
                offsets(&t),
                (0..60).map(|i| i * 100 * MS).collect::<Vec<_>>(),
                "step of {size} ns"
            );
        }
    }

    #[test]
    fn messages_out_of_order_do_not_pass_a_later_step() {
        let mut messages = regular(0, T0, 100 * MS, 20);
        messages.swap(3, 4);
        messages.extend(regular(0, T0 + 2000 * MS - 10 * SEC, 100 * MS, 5));
        let step = step(T0 + 1950 * MS, -10 * SEC as i64);
        let t = Timeline::new(&entries(&messages), &[step]);
        let mut expected: Vec<_> = (0..25).map(|i| i * 100 * MS).collect();
        expected[4] = 400 * MS;
        expected[3] = 400 * MS;
        assert_eq!(offsets(&t), expected);
    }

    #[test]
    fn a_slow_topic_passes_a_step_with_the_others() {
        let size = 10 * SEC;
        let mut messages = regular(0, T0, 100 * MS, 10);
        messages.insert(1, (1, T0));
        messages.extend(regular(0, T0 + SEC - size, 100 * MS, 290));
        messages.push((1, T0 + 30 * SEC - size));
        let t = Timeline::new(&entries(&messages), &[step(T0 + 950 * MS, -(size as i64))]);
        assert_eq!(t.offset(0, messages.len() - 1), 30 * SEC);
    }

    #[test]
    fn many_steps_are_read_at_once() {
        let steps = vec![step(T0 + SEC, 1); 200_000];
        let messages = entries(&regular(0, T0, MS, 200_000));
        let start = std::time::Instant::now();
        Timeline::new(&messages, &steps);
        assert!(start.elapsed() < std::time::Duration::from_secs(5));
    }

    #[test]
    fn the_typical_interval_does_not_depend_on_the_file_order() {
        let mut messages = Vec::new();
        for start in [T0, T0 + 3600 * SEC] {
            messages.extend([1, 0, 3, 2, 5, 4].map(|i| (0, start + i * 100 * MS)));
        }
        let t = Timeline::new(&entries(&messages), &[]);
        assert_eq!(t.offset(1, 7), 600 * MS);
    }

    #[test]
    fn two_steps_that_cancel_out_are_both_taken_out() {
        let size = 100 * SEC;
        let mut messages = regular(0, T0, 100 * MS, 5);
        messages.extend(regular(0, T0 + size + 500 * MS, 100 * MS, 5));
        messages.extend(regular(0, T0 + 1000 * MS, 100 * MS, 5));
        let steps = [
            step(T0 + 450 * MS, size as i64),
            step(T0 + size + 950 * MS, -(size as i64)),
        ];
        let t = Timeline::new(&entries(&messages), &steps);
        assert_eq!(
            offsets(&t),
            (0..15).map(|i| i * 100 * MS).collect::<Vec<_>>()
        );
    }

    fn stepped_recording() -> Recording {
        let mut recording = Recording::new();
        for i in 0..4 {
            recording.json("/status", T0 + i * SEC, "{}");
        }
        recording.metadata(clock_step_metadata(T0 + 3500 * MS, 5 * SEC as i64));
        recording.json("/clock_step", T0 + 8500 * MS, "{}");
        for i in 4..7 {
            recording.json("/status", T0 + 5 * SEC + i * SEC, "{}");
        }
        recording
    }

    const STEPPED: [u64; 7] = [0, 1, 2, 3, 4, 5, 6];

    fn status_offsets(timeline: &Timeline) -> Vec<u64> {
        [0, 1, 2, 3, 5, 6, 7]
            .iter()
            .map(|i| timeline.offset(0, *i))
            .collect()
    }

    #[test]
    fn steps_are_read_through_the_summary() {
        let data = stepped_recording().finish();
        let summary = Summary::read(&data).unwrap().unwrap();
        assert_eq!(indexed_entries(&data, &summary, |_| true).unwrap().len(), 8);
        assert_eq!(indexed_clock_steps(&data, &summary).unwrap().len(), 1);
        let t = Timeline::read(&data, Some(&summary), |_| true).unwrap();
        assert_eq!(status_offsets(&t), STEPPED.map(|s| s * SEC));
    }

    #[test]
    fn steps_are_read_from_a_file_without_a_summary() {
        let data = stepped_recording().truncated();
        assert!(!matches!(Summary::read(&data), Ok(Some(_))));
        let t = Timeline::read(&data, None, |_| true).unwrap();
        assert_eq!(status_offsets(&t), STEPPED.map(|s| s * SEC));
    }

    #[test]
    fn indexes_and_messages_give_the_same_entries() {
        let data = stepped_recording().finish();
        let summary = Summary::read(&data).unwrap().unwrap();
        let times = |entries: Vec<Entry>| -> Vec<_> {
            entries
                .iter()
                .map(|e| (e.topic.is_some(), e.log_time))
                .collect()
        };
        assert_eq!(
            times(indexed_entries(&data, &summary, |_| true).unwrap()),
            times(streamed_entries(&data, |_| true).unwrap())
        );
    }

    #[test]
    fn malformed_and_other_metadata_is_ignored() {
        let mut bad = clock_step_metadata(T0, SEC as i64);
        bad.metadata.insert("step_ns".into(), "one".into());
        assert_eq!(ClockStep::from_metadata(&bad), None);
        let mut other = clock_step_metadata(T0, SEC as i64);
        other.name = "clock_sync".into();
        assert_eq!(ClockStep::from_metadata(&other), None);
    }
}
