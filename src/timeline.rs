// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Playback time of each recorded message.

use crate::{
    metadata,
    topics::{relative, CLOCK_STEP_TOPIC},
};
use log::warn;
use mcap::{
    read::Options,
    records::{ChunkIndex, Metadata},
    McapResult, MessageStream, Summary,
};
use std::{
    cmp::Reverse,
    collections::{BTreeMap, BinaryHeap, HashMap, VecDeque},
};

/// Name of the MCAP Metadata record that describes one clock step.
const CLOCK_STEP_METADATA: &str = "clock_step";

/// A gap longer than this many typical intervals is shortened to one.
const LONG_GAP: i128 = 10;

/// Most clock steps between two messages that follow each other in the file.
const MAX_STEPS: usize = 8;

/// A gap of at most this many nanoseconds is never shortened.
const SHORTEST_LONG_GAP: i128 = 60_000_000_000;

/// Most messages that are put in order at once.
const WINDOW: usize = 1 << 14;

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

type Entries<'a> = Box<dyn Iterator<Item = Entry> + 'a>;

/// Playback times of the messages of a recording.
///
/// Its size depends on the number of topics, clock steps and shortened pauses,
/// not on the number of messages.
pub struct Timeline<'a> {
    source: Source<'a>,
    steps: Vec<ClockStep>,
    pauses: Vec<Pause>,
}

impl<'a> Timeline<'a> {
    /// Builds the timeline of a recording. Recorded clock steps are taken out,
    /// and each remaining pause longer than 60 s and than about ten typical
    /// intervals of the topic that ends it is shortened to one interval.
    /// `published` tells whether the messages of a topic are sent.
    pub fn read(
        data: &'a [u8],
        summary: Option<&'a Summary>,
        published: &'a dyn Fn(&str) -> bool,
    ) -> McapResult<Self> {
        let steps = clock_steps(data, summary);
        let source = Source {
            data,
            summary: summary.filter(|s| indexes_are_complete(data, s)),
            published,
        };
        let typical = typical_intervals(by_time(source.entries()?, &steps));
        let pauses = long_pauses(by_time(source.entries()?, &steps), &typical);
        Ok(Self {
            source,
            steps,
            pauses,
        })
    }

    /// Whether the messages are sent with the gaps between their log times.
    pub fn keeps_log_gaps(&self) -> bool {
        self.steps.is_empty() && self.pauses.is_empty()
    }

    /// Playback times for one pass through the recording.
    pub fn times(&self) -> McapResult<Times<'_>> {
        Ok(Times::new(
            self.source.entries()?,
            &self.steps,
            &self.pauses,
        ))
    }
}

/// Nanoseconds from the playback time `first` to `due`, or 0 when it is not
/// later.
pub fn offset(first: i128, due: i128) -> u64 {
    u64::try_from(due.saturating_sub(first).max(0)).unwrap_or(u64::MAX)
}

/// Playback times in file order, on a clock that all messages share.
///
/// The times of up to [`WINDOW`] messages further on in the file are known.
pub struct Times<'a> {
    entries: Entries<'a>,
    clock: Continuous<'a>,
    pauses: &'a [Pause],
    /// Playback time of the last message of each topic.
    previous: HashMap<u16, i128>,
    /// Latest playback time so far.
    latest: i128,
    /// Playback times from position `next` on.
    ahead: VecDeque<i128>,
    /// Published messages from position `next` on that are due before all
    /// published messages after them, with their positions.
    earliest: VecDeque<(usize, i128)>,
    next: usize,
}

impl<'a> Times<'a> {
    fn new(entries: Entries<'a>, steps: &'a [ClockStep], pauses: &'a [Pause]) -> Self {
        Self {
            entries,
            clock: Continuous::new(steps),
            pauses,
            previous: HashMap::new(),
            latest: i128::MIN,
            ahead: VecDeque::new(),
            earliest: VecDeque::new(),
            next: 0,
        }
    }

    /// Playback time in nanoseconds of the message at position `index` in the
    /// file. Each position has to be after that of the call before.
    pub fn due(&mut self, index: usize) -> i128 {
        let mut due = i128::MIN;
        while self.next <= index {
            self.fill();
            let Some(time) = self.ahead.pop_front() else {
                return i128::MIN;
            };
            due = time;
            self.next += 1;
            self.earliest.pop_front_if(|(at, _)| *at < self.next);
        }
        self.fill();
        due
    }

    /// Earliest playback time of the published messages among the next
    /// [`WINDOW`] after the last position given to [`Times::due`].
    pub fn earliest(&self) -> i128 {
        self.earliest.front().map_or(i128::MAX, |(_, time)| *time)
    }

    fn fill(&mut self) {
        while self.ahead.len() < WINDOW {
            let Some(entry) = self.entries.next() else {
                return;
            };
            let time = self.place(&entry);
            if entry.published {
                while self
                    .earliest
                    .pop_back_if(|(_, last)| *last > time)
                    .is_some()
                {}
                self.earliest
                    .push_back((self.next + self.ahead.len(), time));
            }
            self.ahead.push_back(time);
        }
    }

    /// Playback time of the next message. One that is earlier than the message
    /// before it on its topic gets the latest time of the messages before it
    /// in the file.
    fn place(&mut self, entry: &Entry) -> i128 {
        let time = self.clock.time(entry);
        let passed = self.pauses.partition_point(|pause| pause.end <= time);
        let removed = passed.checked_sub(1).map_or(0, |i| self.pauses[i].removed);
        let mut time = time - removed;
        if let Some(id) = entry.topic {
            if self.previous.get(&id).is_some_and(|last| time < *last) {
                time = self.latest;
            }
            self.previous.insert(id, time);
            self.latest = self.latest.max(time);
        }
        time
    }
}

/// Log times on the recorder's clock as it ran before the first step.
struct Continuous<'a> {
    clock: Clock<'a>,
    /// Time of the last message of each topic.
    previous: HashMap<u16, i128>,
    latest: Option<i128>,
}

impl<'a> Continuous<'a> {
    fn new(steps: &'a [ClockStep]) -> Self {
        Self {
            clock: Clock::new(steps),
            previous: HashMap::new(),
            latest: None,
        }
    }

    /// Time of the next message in the file.
    fn time(&mut self, entry: &Entry) -> i128 {
        let previous = entry.topic.and_then(|id| self.previous.get(&id).copied());
        let time = self.clock.time(entry.log_time, self.latest, previous);
        if let Some(id) = entry.topic {
            self.previous.insert(id, time);
            self.latest = Some(time);
        }
        time
    }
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

/// Continuous time and topic of the messages that take part in the timeline,
/// by time. A message is out of order when more than [`WINDOW`] messages
/// before it in the file are later.
fn by_time<'a>(
    entries: impl Iterator<Item = Entry> + 'a,
    steps: &'a [ClockStep],
) -> impl Iterator<Item = (i128, u16)> + 'a {
    let mut clock = Continuous::new(steps);
    let mut messages = entries
        .filter_map(move |entry| Some((clock.time(&entry), entry.topic?)))
        .enumerate();
    let mut waiting = BinaryHeap::new();
    std::iter::from_fn(move || {
        while waiting.len() <= WINDOW {
            let Some((index, (time, topic))) = messages.next() else {
                break;
            };
            waiting.push(Reverse((time, index, topic)));
        }
        waiting.pop().map(|Reverse((time, _, topic))| (time, topic))
    })
}

/// Counts of gaps, grouped by size to within 1/64.
#[derive(Default)]
struct Gaps {
    /// Number and sum of the gaps in each group.
    groups: BTreeMap<u32, (u64, i128)>,
    count: u64,
}

impl Gaps {
    fn add(&mut self, gap: i128) {
        let shift = (i128::BITS - gap.leading_zeros()).saturating_sub(7);
        let group = shift * 64 + (gap >> shift) as u32;
        let (count, sum) = self.groups.entry(group).or_default();
        *count += 1;
        *sum += gap;
        self.count += 1;
    }

    /// Mean of the group that holds the median.
    fn median(&self) -> i128 {
        let mut before = 0;
        for (count, sum) in self.groups.values() {
            before += count;
            if before > self.count / 2 {
                return sum / i128::from(*count);
            }
        }
        0
    }
}

/// Median gap between the messages of each topic, for messages given by time.
fn typical_intervals(messages: impl Iterator<Item = (i128, u16)>) -> HashMap<u16, i128> {
    let mut previous: HashMap<u16, i128> = HashMap::new();
    let mut gaps: HashMap<u16, Gaps> = HashMap::new();
    for (time, id) in messages {
        let last = previous.entry(id).or_insert(i128::MAX);
        if *last <= time {
            gaps.entry(id).or_default().add(time - *last);
        } else if *last != i128::MAX {
            continue;
        }
        *last = time;
    }
    gaps.into_iter()
        .map(|(id, gaps)| (id, gaps.median()))
        .filter(|(_, median)| *median > 0)
        .collect()
}

/// A pause that is shortened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Pause {
    /// Continuous time of the message that ends it.
    end: i128,
    /// Nanoseconds taken out up to and including this pause.
    removed: i128,
}

/// The long pauses between messages given by time. A topic without a typical
/// interval uses the longest one of the other topics.
fn long_pauses(
    messages: impl Iterator<Item = (i128, u16)>,
    typical: &HashMap<u16, i128>,
) -> Vec<Pause> {
    let longest = typical.values().max().copied();
    let mut pauses = Vec::new();
    let mut latest: Option<i128> = None;
    let mut removed = 0;
    for (time, id) in messages {
        let interval = typical.get(&id).copied().or(longest);
        if let (Some(latest), Some(interval)) = (latest, interval) {
            let gap = time - latest;
            if gap > SHORTEST_LONG_GAP.max(LONG_GAP * interval) {
                removed += gap - interval;
                pauses.push(Pause { end: time, removed });
            }
        }
        latest = latest.max(Some(time));
    }
    pauses
}

/// Makes entries, with topics numbered in the order they are first seen.
struct Topics<'a> {
    known: HashMap<String, (Option<u16>, bool)>,
    published: &'a dyn Fn(&str) -> bool,
}

impl<'a> Topics<'a> {
    fn new(published: &'a dyn Fn(&str) -> bool) -> Self {
        Self {
            known: HashMap::new(),
            published,
        }
    }

    fn entry(&mut self, topic: &str, log_time: u64) -> Entry {
        let (topic, published) = match self.known.get(topic) {
            Some(known) => *known,
            None => {
                let id = u16::try_from(self.known.len()).ok();
                let id = id.filter(|_| relative(topic) != CLOCK_STEP_TOPIC);
                let new = (id, (self.published)(topic));
                self.known.insert(topic.to_owned(), new);
                new
            }
        };
        Entry {
            topic,
            log_time,
            published,
        }
    }
}

/// Where the log times are read from.
struct Source<'a> {
    data: &'a [u8],
    /// Summary with message indexes that cover the whole file.
    summary: Option<&'a Summary>,
    published: &'a dyn Fn(&str) -> bool,
}

impl<'a> Source<'a> {
    /// Entries in file order, with the same topic numbers in every call.
    fn entries(&self) -> McapResult<Entries<'a>> {
        Ok(match self.summary {
            Some(summary) => Box::new(indexed_entries(self.data, summary, self.published)),
            None => Box::new(streamed_entries(self.data, self.published)?),
        })
    }
}

fn indexes_are_complete(data: &[u8], summary: &Summary) -> bool {
    let Some(stats) = &summary.stats else {
        return false;
    };
    let mut count = 0;
    for chunk in indexed_chunks(summary) {
        let Ok(indexes) = summary.read_message_indexes(data, chunk) else {
            return false;
        };
        count += indexes.values().map(|i| i.len() as u64).sum::<u64>();
    }
    count == stats.message_count
}

/// Chunks with message indexes in file order.
fn indexed_chunks(summary: &Summary) -> Vec<&ChunkIndex> {
    let mut chunks: Vec<_> = summary
        .chunk_indexes
        .iter()
        .filter(|c| !c.message_index_offsets.is_empty())
        .collect();
    chunks.sort_by_key(|c| c.chunk_start_offset);
    chunks
}

/// Entries in file order from the message indexes.
fn indexed_entries<'a>(
    data: &'a [u8],
    summary: &'a Summary,
    published: &'a dyn Fn(&str) -> bool,
) -> impl Iterator<Item = Entry> + 'a {
    let mut topics = Topics::new(published);
    let mut channels: Vec<_> = summary.channels.values().collect();
    channels.sort_by_key(|channel| channel.id);
    for channel in channels {
        topics.entry(&channel.topic, 0);
    }
    indexed_chunks(summary).into_iter().flat_map(move |chunk| {
        let mut messages = Vec::new();
        for (channel, records) in summary
            .read_message_indexes(data, chunk)
            .unwrap_or_default()
        {
            let entry = topics.entry(&channel.topic, 0);
            messages.extend(records.into_iter().map(|r| {
                let log_time = r.log_time;
                (r.offset, Entry { log_time, ..entry })
            }));
        }
        messages.sort_by_key(|(offset, _)| *offset);
        messages.into_iter().map(|(_, entry)| entry)
    })
}

/// Entries in file order from the messages themselves.
fn streamed_entries<'a>(
    data: &'a [u8],
    published: &'a dyn Fn(&str) -> bool,
) -> McapResult<impl Iterator<Item = Entry> + 'a> {
    let mut topics = Topics::new(published);
    Ok(
        MessageStream::new_with_options(data, Options::IgnoreEndMagic.into())?
            .filter_map(Result::ok)
            .map(move |m| topics.entry(&m.channel.topic, m.log_time)),
    )
}

/// Clock steps in file order.
fn clock_steps(data: &[u8], summary: Option<&Summary>) -> Vec<ClockStep> {
    metadata::read(data, summary, CLOCK_STEP_METADATA)
        .into_iter()
        .filter_map(|record| {
            record
                .inspect_err(|e| warn!("Ignoring unreadable clock_step record: {e}"))
                .ok()
        })
        .filter_map(|record| ClockStep::from_metadata(&record))
        .collect()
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

    /// Playback times of all messages.
    fn all(mut times: Times) -> Vec<i128> {
        times.fill();
        let mut due = Vec::new();
        while !times.ahead.is_empty() {
            due.push(times.due(due.len()));
        }
        due
    }

    fn play(messages: &[(u16, u64)], steps: &[ClockStep]) -> Vec<i128> {
        let entries = entries(messages);
        let by_time = || by_time(entries.iter().copied(), steps);
        let pauses = long_pauses(by_time(), &typical_intervals(by_time()));
        all(Times::new(
            Box::new(entries.iter().copied()),
            steps,
            &pauses,
        ))
    }

    fn offsets(play: &[i128]) -> Vec<u64> {
        play.iter().map(|due| offset(play[0], *due)).collect()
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
        let t = play(&regular(0, T0, 100 * MS, 5), &[]);
        assert_eq!(offsets(&t), [0, 100 * MS, 200 * MS, 300 * MS, 400 * MS]);
    }

    #[test]
    fn a_message_before_the_first_is_due_at_once() {
        let messages = [(0, T0), (1, T0 - 38_000), (0, T0 + 100 * MS)];
        let t = play(&messages, &[]);
        assert_eq!(offsets(&t), [0, 0, 100 * MS]);
    }

    #[test]
    fn extreme_log_times_do_not_overflow() {
        let t = play(&[(0, u64::MAX), (1, 0), (2, u64::MAX)], &[]);
        assert_eq!(offsets(&t), [0, 0, 0]);
        let t = play(&[(0, 0), (1, u64::MAX)], &[]);
        assert_eq!(offsets(&t), [0, u64::MAX]);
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
        let typical = typical_intervals(by_time(messages.into_iter(), &[]));
        assert_eq!(typical.get(&0), Some(&i128::from(100 * MS)));
        assert_eq!(typical.get(&1), None);
    }

    /// Offset of a message that comes `gap` after five regular ones, and of
    /// the next one.
    fn after_a_gap(interval: u64, gap: u64) -> [u64; 2] {
        let mut messages = regular(0, T0, interval, 5);
        messages.extend(regular(0, T0 + 4 * interval + gap, interval, 2));
        let t = play(&messages, &[]);
        [offset(t[0], t[5]), offset(t[0], t[6])]
    }

    #[test]
    fn a_gap_of_a_minute_is_kept_and_a_longer_one_is_shortened() {
        for gap in [1001 * MS, 59 * SEC, 60 * SEC] {
            let expected = [400 * MS + gap, 500 * MS + gap];
            assert_eq!(after_a_gap(100 * MS, gap), expected);
        }
        for gap in [60 * SEC + 1, 61 * SEC] {
            assert_eq!(after_a_gap(100 * MS, gap), [500 * MS, 600 * MS]);
        }
    }

    #[test]
    fn a_gap_of_ten_long_intervals_is_kept_and_a_longer_one_is_shortened() {
        let interval = 10 * SEC;
        assert_eq!(after_a_gap(interval, 100 * SEC), [140 * SEC, 150 * SEC]);
        assert_eq!(after_a_gap(interval, 101 * SEC), [50 * SEC, 60 * SEC]);
    }

    #[test]
    fn a_topic_sent_in_bursts_keeps_its_pauses() {
        let messages: Vec<_> = (0..4)
            .flat_map(|i| regular(0, T0 + i * 55 * SEC, 10 * MS, 20))
            .collect();
        let t = play(&messages, &[]);
        let recorded: Vec<_> = messages.iter().map(|(_, time)| time - T0).collect();
        assert_eq!(offsets(&t), recorded);
    }

    #[test]
    fn a_slow_topic_keeps_its_gaps_beside_a_fast_one() {
        let mut messages = regular(0, T0, 10 * MS, 20);
        messages.extend(regular(1, T0 + 190 * MS, SEC, 4));
        let t = play(&messages, &[]);
        assert_eq!(offset(t[0], t[23]), 3190 * MS);
    }

    #[test]
    fn messages_written_late_do_not_shorten_the_playback() {
        let mut messages = regular(0, T0, 10 * MS, 50);
        messages.push((1, T0 + 1500 * MS));
        messages.extend(regular(0, T0 + 500 * MS, 10 * MS, 100));
        messages.push((1, T0 + 1510 * MS));
        let t = play(&messages, &[]);
        assert_eq!(offset(t[0], t[50]), 1500 * MS);
        assert_eq!(offset(t[0], t[51]), 500 * MS);
        assert_eq!(offset(t[0], t[151]), 1510 * MS);
    }

    #[test]
    fn an_unrecorded_step_before_a_single_message_topic_is_shortened() {
        let mut messages = regular(0, T0, 100 * MS, 5);
        messages.push((1, T0 + 86_400 * SEC));
        let t = play(&messages, &[]);
        assert_eq!(offset(t[0], t[5]), 500 * MS);
    }

    #[test]
    fn a_recorded_forward_step_is_taken_out_exactly() {
        let size = 5 * SEC;
        let mut messages = regular(0, T0, SEC, 4);
        messages.extend(regular(0, T0 + 4 * SEC + size, SEC, 3));
        let t = play(&messages, &[step(T0 + 3500 * MS, size as i64)]);
        assert_eq!(offsets(&t), (0..7).map(|i| i * SEC).collect::<Vec<_>>());
    }

    #[test]
    fn a_recorded_backward_step_is_taken_out_exactly() {
        let size = 60 * SEC;
        let mut messages = regular(0, T0, 100 * MS, 10);
        messages.extend(regular(0, T0 + 1000 * MS - size, 100 * MS, 700));
        let t = play(&messages, &[step(T0 + 950 * MS, -(size as i64))]);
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
            let t = play(&messages, &[step(T0 + 150 * MS, size)]);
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
            let t = play(&messages, &[step(T0 + 950 * MS, size)]);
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
            let t = play(&messages, &[step(T0 + 950 * MS, size)]);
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
        let t = play(&messages, &[step(T0 + 99 * SEC, size)]);
        assert_eq!(offset(t[0], t[5]), 9 * SEC);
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
        let t = play(&messages, &steps);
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
            let t = play(&messages, &[step]);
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
        let t = play(&messages, &[step]);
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
        let t = play(&messages, &[step(T0 + 950 * MS, -(size as i64))]);
        assert_eq!(offset(t[0], t[messages.len() - 1]), 30 * SEC);
    }

    #[test]
    fn many_steps_are_read_at_once() {
        let steps = vec![step(T0 + SEC, 1); 200_000];
        let messages = regular(0, T0, MS, 200_000);
        let start = std::time::Instant::now();
        play(&messages, &steps);
        assert!(start.elapsed() < std::time::Duration::from_secs(5));
    }

    #[test]
    fn the_typical_interval_does_not_depend_on_the_file_order() {
        let mut messages = Vec::new();
        for start in [T0, T0 + 3600 * SEC] {
            messages.extend([1, 0, 3, 2, 5, 4].map(|i| (0, start + i * 100 * MS)));
        }
        let t = play(&messages, &[]);
        assert_eq!(offset(t[1], t[7]), 600 * MS);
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
        let t = play(&messages, &steps);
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
        let t = all(timeline.times().unwrap());
        [0, 1, 2, 3, 5, 6, 7].map(|i| offset(t[0], t[i])).to_vec()
    }

    #[test]
    fn steps_are_read_through_the_summary() {
        let data = stepped_recording().finish();
        let summary = Summary::read(&data).unwrap().unwrap();
        assert!(indexes_are_complete(&data, &summary));
        assert_eq!(indexed_entries(&data, &summary, &|_| true).count(), 8);
        assert_eq!(clock_steps(&data, Some(&summary)).len(), 1);
        let t = Timeline::read(&data, Some(&summary), &|_| true).unwrap();
        assert_eq!(status_offsets(&t), STEPPED.map(|s| s * SEC));
    }

    #[test]
    fn steps_are_read_from_a_file_without_a_summary() {
        let data = stepped_recording().truncated();
        assert!(!matches!(Summary::read(&data), Ok(Some(_))));
        let t = Timeline::read(&data, None, &|_| true).unwrap();
        assert_eq!(status_offsets(&t), STEPPED.map(|s| s * SEC));
    }

    #[test]
    fn indexes_and_messages_give_the_same_entries() {
        let data = stepped_recording().finish();
        let summary = Summary::read(&data).unwrap().unwrap();
        let times = |entries: Entries| -> Vec<_> {
            entries.map(|e| (e.topic.is_some(), e.log_time)).collect()
        };
        assert_eq!(
            times(Box::new(indexed_entries(&data, &summary, &|_| true))),
            times(Box::new(streamed_entries(&data, &|_| true).unwrap()))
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

    #[test]
    fn the_interval_of_uneven_gaps_is_within_a_sixty_fourth_of_the_median() {
        let mut gaps = Gaps::default();
        let sizes: Vec<_> = (0..1001).map(|i| 90_000_000 + i * 20_000).collect();
        sizes.iter().for_each(|gap| gaps.add(*gap));
        assert!((gaps.median() - sizes[500]).abs() <= sizes[500] / 64);
        let mut gaps = Gaps::default();
        for gap in [0, 0, 63, 64, i128::from(u64::MAX)] {
            gaps.add(gap);
        }
        assert_eq!(gaps.median(), 63);
    }

    #[test]
    fn the_times_known_ahead_are_limited() {
        let count = 3 * WINDOW;
        let mut messages = regular(0, T0 + SEC, MS, count as u64);
        messages[WINDOW + 5] = (1, T0);
        let entries = entries(&messages);
        let mut times = Times::new(Box::new(entries.iter().copied()), &[], &[]);
        for i in 0..count {
            assert_eq!(times.due(i), i128::from(messages[i].1));
            assert!(times.ahead.len() <= WINDOW && times.earliest.len() <= WINDOW);
            let expected = match i {
                5..=16388 => Some(T0),
                _ => messages.get(i + 1).map(|(_, time)| *time),
            };
            assert_eq!(
                times.earliest(),
                expected.map_or(i128::MAX, i128::from),
                "{i}"
            );
        }
        assert_eq!(times.due(count), i128::MIN);
    }

    #[test]
    fn a_pause_is_found_after_many_messages() {
        let count = 2 * WINDOW;
        let mut messages = regular(0, T0, MS, count as u64);
        messages.extend(regular(0, T0 + 3600 * SEC, MS, count as u64));
        let t = play(&messages, &[]);
        assert_eq!(
            offsets(&t),
            (0..2 * count as u64).map(|i| i * MS).collect::<Vec<_>>()
        );
    }
}
