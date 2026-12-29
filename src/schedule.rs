// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Order in which the messages of a recording are sent.

use crate::timeline::Timeline;
use mcap::Message;
use std::collections::BTreeMap;

/// Most bytes of messages held at once.
pub const MAX_HELD: usize = 64 << 20;

/// Yields messages by playback time, and those with the same time in file
/// order.
///
/// A message is held while one that is due before it is still to be read.
/// When more than [`MAX_HELD`] bytes are held, the one due first is yielded
/// without waiting, and a message read later that was due before it is
/// yielded as soon as it is read.
pub struct Schedule<'a, I> {
    messages: I,
    timeline: &'a Timeline,
    held: BTreeMap<(i128, usize), Message<'static>>,
    held_bytes: usize,
    max_held: usize,
    /// Position in the file after the last message read.
    next: usize,
}

impl<'a, I> Schedule<'a, I>
where
    I: Iterator<Item = (usize, Message<'static>)>,
{
    /// `messages` are the published messages with their position in the file,
    /// in file order.
    pub fn new(messages: I, timeline: &'a Timeline) -> Self {
        Self {
            messages,
            timeline,
            held: BTreeMap::new(),
            held_bytes: 0,
            max_held: MAX_HELD,
            next: 0,
        }
    }

    fn release(&mut self) -> Option<(usize, Message<'static>)> {
        let ((_, index), message) = self.held.pop_first()?;
        self.held_bytes -= size(&message);
        Some((index, message))
    }
}

impl<I> Iterator for Schedule<'_, I>
where
    I: Iterator<Item = (usize, Message<'static>)>,
{
    type Item = (usize, Message<'static>);

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            if let Some(((due, _), _)) = self.held.first_key_value() {
                if *due <= self.timeline.earliest_from(self.next) || self.held_bytes > self.max_held
                {
                    return self.release();
                }
            }
            let Some((index, message)) = self.messages.next() else {
                return self.release();
            };
            self.next = index + 1;
            self.held_bytes += size(&message);
            self.held.insert((self.timeline.due(index), index), message);
        }
    }
}

/// Bytes counted for a held message.
fn size(message: &Message) -> usize {
    size_of::<Message>() + message.data.len()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{Recording, MS, SEC, T0};

    /// Positions in the order they are yielded, and the most bytes held.
    fn order(data: &[u8], published: fn(&str) -> bool, max_held: usize) -> (Vec<usize>, usize) {
        let timeline = Timeline::read(data, None, published).unwrap();
        let messages = crate::messages(data)
            .unwrap()
            .enumerate()
            .filter(|(_, m)| published(&m.channel.topic));
        let mut schedule = Schedule {
            max_held,
            ..Schedule::new(messages, &timeline)
        };
        let mut most = 0;
        let mut order = Vec::new();
        while let Some((index, _)) = schedule.next() {
            order.push(index);
            most = most.max(schedule.held_bytes);
        }
        assert_eq!(schedule.held_bytes, 0);
        (order, most)
    }

    fn recording(messages: &[(&str, u64)]) -> Vec<u8> {
        let mut recording = Recording::new();
        for (topic, log_time) in messages {
            recording.json(topic, *log_time, "{}");
        }
        recording.finish()
    }

    #[test]
    fn messages_in_order_are_not_held() {
        let messages: Vec<_> = (0..50).map(|i| ("/a", T0 + i * 10 * MS)).collect();
        let (order, most) = order(&recording(&messages), |_| true, MAX_HELD);
        assert_eq!(order, (0..50).collect::<Vec<_>>());
        assert_eq!(most, 0);
    }

    #[test]
    fn messages_written_late_are_sent_when_due() {
        let data = recording(&[
            ("/a", T0),
            ("/b", T0 + 1400 * MS),
            ("/a", T0 + 100 * MS),
            ("/c", T0 + 100 * MS),
            ("/a", T0 + 200 * MS),
            ("/b", T0 + 1500 * MS),
        ]);
        assert_eq!(order(&data, |_| true, MAX_HELD).0, [0, 2, 3, 4, 1, 5]);
    }

    #[test]
    fn messages_that_are_not_published_hold_nothing() {
        let data = recording(&[("/a", T0 + SEC), ("/b", T0 + 2 * SEC), ("/ignored", T0)]);
        let (order, most) = order(&data, |topic| topic != "/ignored", MAX_HELD);
        assert_eq!(order, [0, 1]);
        assert_eq!(most, 0);
    }

    #[test]
    fn the_bytes_held_are_limited() {
        let mut messages = vec![("/a", T0)];
        messages.extend((1..=100).map(|i| ("/a", T0 + i * 10 * MS)));
        messages.push(("/late", T0 + 5 * MS));
        let data = recording(&messages);
        assert_eq!(order(&data, |_| true, MAX_HELD).0[..3], [0, 101, 1]);

        let one = size_of::<Message>() + 2;
        let (order, most) = order(&data, |_| true, 10 * one);
        assert_eq!(order.len(), 102);
        assert_eq!(most, 10 * one);
        assert_eq!(order[..91], (0..91).collect::<Vec<_>>());
        assert_eq!(
            order[91..],
            [&[101][..], &(91..101).collect::<Vec<_>>()].concat()
        );
    }

    #[test]
    fn an_unrecorded_step_back_keeps_the_file_order() {
        for topics in [["/a", "/b"], ["/b", "/a"]] {
            let mut messages = Vec::new();
            for i in 0..20 {
                let start = if i < 10 { T0 } else { T0 - 3600 * SEC };
                messages.push((topics[0], start + i * 100 * MS));
                messages.push((topics[1], start + i * 100 * MS + 50 * MS));
            }
            let (order, most) = order(&recording(&messages), |_| true, MAX_HELD);
            assert_eq!(order, (0..40).collect::<Vec<_>>());
            assert_eq!(most, 0);
        }
    }
}
