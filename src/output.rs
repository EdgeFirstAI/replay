// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Publishing on Zenoh with the recorded encoding and time.

use std::{error::Error, time::Duration};
use zenoh::{
    bytes::{Encoding, ZBytes},
    time::{Timestamp, TimestampId, NTP64},
    Session, Wait,
};

/// Publishes samples that share one timestamp.
pub struct Output<'a> {
    pub session: &'a Session,
    pub timestamp: Option<Timestamp>,
}

impl Output<'_> {
    /// Publishes `payload` on `key`, blocking until it is handed to Zenoh.
    pub fn put(
        &self,
        key: &str,
        payload: impl Into<ZBytes>,
        encoding: Encoding,
    ) -> Result<(), Box<dyn Error>> {
        self.session
            .put(key, payload)
            .encoding(encoding)
            .timestamp(self.timestamp)
            .wait()
            .map_err(|e| format!("zenoh put on {key} failed: {e:?}").into())
    }
}

/// Zenoh timestamp of a time in nanoseconds since the UNIX epoch, or `None`
/// when Zenoh cannot represent it.
pub fn timestamp(nanos: u64, id: TimestampId) -> Option<Timestamp> {
    let time = Duration::from_nanos(nanos);
    u32::try_from(time.as_secs())
        .ok()
        .map(|_| Timestamp::new(NTP64::from(time), id))
}

/// Zenoh encoding for an MCAP message encoding and schema name. A message
/// encoding that Zenoh has no name for is carried as text.
pub fn encoding(message_encoding: &str, schema: &str) -> Encoding {
    let encoding = match message_encoding {
        "" => Encoding::ZENOH_BYTES,
        "cdr" => Encoding::APPLICATION_CDR,
        "json" => Encoding::APPLICATION_JSON,
        "cbor" => Encoding::APPLICATION_CBOR,
        "protobuf" => Encoding::APPLICATION_PROTOBUF,
        other if schema.is_empty() => return Encoding::from(other),
        other => return Encoding::from(format!("{other};{schema}")),
    };
    if schema.is_empty() {
        encoding
    } else {
        encoding.with_schema(schema)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timestamps_keep_every_nanosecond() {
        for nanos in [0, 1, 1_798_400_000_123_456_789, 1_798_400_000_999_999_999] {
            let ts = timestamp(nanos, TimestampId::rand()).unwrap();
            assert_eq!(ts.get_time().as_nanos(), nanos);
        }
    }

    #[test]
    fn times_beyond_the_zenoh_range_have_no_timestamp() {
        assert!(timestamp(u64::MAX, TimestampId::rand()).is_none());
    }

    #[test]
    fn encodings_follow_the_channel() {
        assert_eq!(
            encoding("cdr", "sensor_msgs/msg/Imu").to_string(),
            "application/cdr;sensor_msgs/msg/Imu"
        );
        assert_eq!(encoding("json", "").to_string(), "application/json");
        assert_eq!(encoding("ros1", "").to_string(), "zenoh/bytes;ros1");
        assert_eq!(encoding("ros1", "a/B").to_string(), "zenoh/bytes;ros1;a/B");
        assert_eq!(encoding("", ""), Encoding::ZENOH_BYTES);
    }
}
