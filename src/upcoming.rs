// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Messages read ahead of the time they are sent, so that their video can be
//! decoded early.

use crate::{
    schedule::{size, MAX_HELD},
    timeline::offset,
};
use mcap::Message;
use std::{collections::VecDeque, time::Duration};

/// Playback time by which messages are read ahead of the next one to send.
pub const AHEAD: Duration = Duration::from_secs(2);

/// A message with its playback time.
pub struct Item {
    pub due: i128,
    pub message: Message<'static>,
}

/// Yields the messages of an iterator, and separately the ones with video up
/// to [`AHEAD`] earlier.
pub struct Upcoming<I> {
    messages: I,
    is_video: fn(&Message) -> bool,
    read: VecDeque<Item>,
    read_bytes: usize,
    max_read: usize,
    /// How many of the messages in `read` were passed by [`Self::next_video`].
    passed: usize,
}

impl<I> Upcoming<I>
where
    I: Iterator<Item = Item>,
{
    pub fn new(messages: I, is_video: fn(&Message) -> bool) -> Self {
        Self {
            messages,
            is_video,
            read: VecDeque::new(),
            read_bytes: 0,
            max_read: MAX_HELD,
            passed: 0,
        }
    }

    /// The next message to send.
    pub fn peek(&mut self) -> Option<&Item> {
        if self.read.is_empty() {
            self.read_one();
        }
        self.read.front()
    }

    /// Takes the next message to send.
    pub fn pop(&mut self) -> Option<Item> {
        self.peek()?;
        let item = self.read.pop_front()?;
        self.read_bytes -= size(&item.message);
        self.passed = self.passed.saturating_sub(1);
        Some(item)
    }

    /// The next message with video that was neither returned here nor taken.
    /// `None` when it is not among those due within [`AHEAD`] of the next
    /// message to send, or among the first [`MAX_HELD`] bytes.
    pub fn next_video(&mut self) -> Option<&Item> {
        let first = self.peek()?.due;
        loop {
            while self.passed < self.read.len() {
                let index = self.passed;
                let item = &self.read[index];
                if u128::from(offset(first, item.due)) > AHEAD.as_nanos() {
                    return None;
                }
                self.passed += 1;
                if (self.is_video)(&item.message) {
                    return self.read.get(index);
                }
            }
            if self.read_bytes > self.max_read || !self.read_one() {
                return None;
            }
        }
    }

    fn read_one(&mut self) -> bool {
        let Some(item) = self.messages.next() else {
            return false;
        };
        self.read_bytes += size(&item.message);
        self.read.push_back(item);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{Recording, MS, SEC, T0};

    fn upcoming(messages: &[(&str, u64)]) -> Upcoming<impl Iterator<Item = Item>> {
        let mut recording = Recording::new();
        for (topic, at) in messages {
            recording.json(topic, T0 + at, "{}");
        }
        let data = recording.finish();
        let messages: Vec<_> = crate::messages(&data).unwrap().collect();
        let items = messages.into_iter().map(|message| Item {
            due: message.log_time.into(),
            message,
        });
        Upcoming::new(items, |message| message.channel.topic == "/video")
    }

    fn at(item: Option<&Item>) -> Option<u64> {
        item.map(|item| item.message.log_time - T0)
    }

    #[test]
    fn video_is_returned_before_it_is_sent_and_every_message_is_sent() {
        let mut upcoming = upcoming(&[
            ("/imu", 0),
            ("/video", 10 * MS),
            ("/imu", 20 * MS),
            ("/video", 30 * MS),
        ]);
        assert_eq!(at(upcoming.next_video()), Some(10 * MS));
        assert_eq!(at(upcoming.next_video()), Some(30 * MS));
        assert_eq!(at(upcoming.next_video()), None);
        let sent: Vec<_> = std::iter::from_fn(|| at(upcoming.pop().as_ref())).collect();
        assert_eq!(sent, [0, 10 * MS, 20 * MS, 30 * MS]);
    }

    #[test]
    fn video_that_was_sent_is_not_returned() {
        let mut upcoming = upcoming(&[("/video", 0), ("/video", MS), ("/video", 2 * MS)]);
        assert_eq!(at(upcoming.pop().as_ref()), Some(0));
        assert_eq!(at(upcoming.next_video()), Some(MS));
        upcoming.pop();
        upcoming.pop();
        assert_eq!(at(upcoming.next_video()), None);
    }

    #[test]
    fn the_messages_read_ahead_are_limited_when_they_are_empty() {
        let mut recording = Recording::new();
        recording.json("/imu", T0, "");
        let data = recording.finish();
        let message = crate::messages(&data).unwrap().next().unwrap();
        assert!(message.data.is_empty());
        let items = std::iter::repeat_with(|| Item {
            due: 0,
            message: message.clone(),
        });
        let mut upcoming = Upcoming {
            max_read: 10 * size_of::<Message>(),
            ..Upcoming::new(items.take(1000), |_| false)
        };
        let mut sent = 0;
        loop {
            assert!(upcoming.next_video().is_none());
            assert!(upcoming.read.len() <= 11, "{}", upcoming.read.len());
            if upcoming.pop().is_none() {
                break;
            }
            sent += 1;
        }
        assert_eq!(sent, 1000);
        assert_eq!(upcoming.read_bytes, 0);
    }

    #[test]
    fn video_far_ahead_is_returned_when_the_messages_before_it_were_sent() {
        let mut upcoming = upcoming(&[("/imu", 0), ("/imu", SEC), ("/video", 3 * SEC)]);
        assert_eq!(at(upcoming.next_video()), None);
        upcoming.pop();
        assert_eq!(at(upcoming.next_video()), Some(3 * SEC));
    }
}
