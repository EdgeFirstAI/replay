// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Shifts the times inside CDR messages, located through the `ros2msg`
//! definition recorded with the channel.

use edgefirst_schemas::builtin_interfaces::Time;
use log::warn;
use mcap::{Channel, Schema};
use std::collections::{HashMap, HashSet};

const NANOS_PER_SEC: i128 = 1_000_000_000;

/// Most elements in an array of fixed size.
const MAX_ARRAY: usize = 1 << 20;

/// Most strings, times and nested messages walked in one message.
const MAX_ELEMENTS: usize = 1 << 20;

/// Most types nested in one another, the message included.
const MAX_DEPTH: usize = 32;

/// Fields of the type `builtin_interfaces/Time` that hold a duration, an
/// offset from a date or the time of another clock, by message type and name.
const OTHER_TIMES: [(&str, &str); 5] = [
    ("edgefirst_msgs/Detect", "input_timestamp"),
    ("edgefirst_msgs/Detect", "model_time"),
    ("edgefirst_msgs/Detect", "output_time"),
    ("edgefirst_msgs/LocalTime", "time"),
    ("sensor_msgs/TimeReference", "time_ref"),
];

/// Shifts the times of messages, keeping the layout of each schema.
#[derive(Default)]
pub struct Restamper {
    /// Layouts by the id of the schema in the file.
    layouts: HashMap<u16, Option<Layout>>,
    /// Topics with a message that could not be shifted.
    reported: HashSet<String>,
}

impl Restamper {
    /// Adds `offset` nanoseconds to every `builtin_interfaces/Time` in a
    /// message of `channel`, except those that are zero or in
    /// [`OTHER_TIMES`]. Messages that are not CDR are left alone. So are those
    /// whose layout is unknown, with one warning per schema, and those that
    /// have no schema or do not match their layout, with one warning per
    /// topic. The channels of all calls come from one file.
    pub fn shift(&mut self, channel: &Channel, data: &mut [u8], offset: i64) {
        if channel.message_encoding != "cdr" {
            return;
        }
        let Some(schema) = &channel.schema else {
            if self.reported.insert(channel.topic.clone()) {
                warn!("Times on {} are not shifted: no schema", channel.topic);
            }
            return;
        };
        let layout = self.layouts.entry(schema.id).or_insert_with(|| {
            let layout = Layout::of(schema);
            if layout.is_none() {
                warn!("Times in {} are not shifted: unknown layout", schema.name);
            }
            layout
        });
        let Some(layout) = layout else {
            return;
        };
        if layout.shift(data, offset).is_none() && self.reported.insert(channel.topic.clone()) {
            warn!(
                "Times in messages on {} are not shifted when they do not match {}",
                channel.topic, schema.name
            );
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    /// A number of this many bytes.
    Number(usize),
    Text,
    WideText,
    Time,
    /// A time in [`OTHER_TIMES`].
    OtherTime,
    Struct(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Count {
    Fixed(usize),
    Sequence,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Field {
    kind: Kind,
    count: Count,
}

/// A message type.
#[derive(Debug)]
struct Type {
    fields: Vec<Field>,
    /// Fewest bytes a value is encoded in, at least 1.
    min_size: usize,
    has_time: bool,
    /// Most types nested in one another, this one included.
    depth: usize,
}

/// Fields of a message type and of the types it contains.
#[derive(Debug)]
struct Layout {
    /// Each type comes after the types it contains.
    types: Vec<Type>,
    /// Fields of the message up to its last time.
    root: Vec<Field>,
}

impl Layout {
    fn of(schema: &Schema) -> Option<Self> {
        if schema.encoding != "ros2msg" {
            return None;
        }
        Self::parse(&schema.name, std::str::from_utf8(&schema.data).ok()?)
    }

    fn parse(name: &str, definition: &str) -> Option<Self> {
        if short_name(name) == "builtin_interfaces/Time" {
            return Some(Self {
                types: Vec::new(),
                root: vec![Field {
                    kind: Kind::Time,
                    count: Count::Fixed(1),
                }],
            });
        }
        let definitions = Definitions::split(name, definition);
        if definitions.is_empty(&short_name(name)) {
            return None;
        }
        let mut builder = Builder {
            definitions: &definitions,
            types: Vec::new(),
            ids: HashMap::new(),
            open: Vec::new(),
        };
        let id = builder.build(&short_name(name))?;
        let types = builder.types;
        let fields = &types[id].fields;
        let last = fields.iter().rposition(|f| has_time(&types, f.kind));
        let root = fields[..last.map_or(0, |i| i + 1)].to_vec();
        Some(Self { types, root })
    }

    /// Returns `None`, with `data` unchanged, when it does not fit the layout.
    fn shift(&self, data: &mut [u8], offset: i64) -> Option<()> {
        if self.root.is_empty() {
            return Some(());
        }
        let big_endian = match data.get(..4)? {
            [0, 0, ..] => true,
            [0, 1, ..] => false,
            _ => return None,
        };
        let mut cursor = Cursor {
            data: &data[4..],
            at: 0,
            big_endian,
            times: Vec::new(),
            elements: MAX_ELEMENTS,
        };
        self.walk(&self.root, &mut cursor)?;
        for at in std::mem::take(&mut cursor.times) {
            shift_time(&mut data[4 + at..][..8], big_endian, offset);
        }
        Some(())
    }

    fn walk(&self, fields: &[Field], cursor: &mut Cursor) -> Option<()> {
        for field in fields {
            let count = match field.count {
                Count::Fixed(count) => count,
                Count::Sequence => cursor.length()?,
            };
            if count.checked_mul(min_size(&self.types, field.kind))? > cursor.remaining() {
                return None;
            }
            if let Kind::Number(size) = field.kind {
                if count > 0 {
                    cursor.align(size);
                    cursor.skip(count * size)?;
                }
                continue;
            }
            cursor.elements = cursor.elements.checked_sub(count)?;
            for _ in 0..count {
                match field.kind {
                    Kind::Number(_) => {}
                    Kind::Text => {
                        let length = cursor.length()?;
                        cursor.skip(length)?;
                    }
                    Kind::WideText => {
                        let length = cursor.length()?;
                        cursor.skip(length.checked_mul(2)?)?;
                    }
                    Kind::Time => {
                        cursor.align(4);
                        cursor.times.push(cursor.at);
                        cursor.skip(8)?;
                    }
                    Kind::OtherTime => {
                        cursor.align(4);
                        cursor.skip(8)?;
                    }
                    Kind::Struct(id) => self.walk(&self.types[id].fields, cursor)?,
                }
            }
        }
        Some(())
    }
}

fn has_time(types: &[Type], kind: Kind) -> bool {
    match kind {
        Kind::Time => true,
        Kind::Struct(id) => types[id].has_time,
        _ => false,
    }
}

/// Fewest bytes a value of `kind` is encoded in, without padding.
fn min_size(types: &[Type], kind: Kind) -> usize {
    match kind {
        Kind::Number(size) => size,
        Kind::Text | Kind::WideText => 4,
        Kind::Time | Kind::OtherTime => 8,
        Kind::Struct(id) => types[id].min_size,
    }
}

/// Adds `offset` nanoseconds to `time`, unless it is zero or the result does
/// not fit.
pub fn shifted(time: Time, offset: i64) -> Time {
    let mut bytes = [time.sec.to_le_bytes(), time.nanosec.to_le_bytes()].concat();
    shift_time(&mut bytes, false, offset);
    let word = |at: usize| [bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]];
    Time {
        sec: i32::from_le_bytes(word(0)),
        nanosec: u32::from_le_bytes(word(4)),
    }
}

fn shift_time(time: &mut [u8], big_endian: bool, offset: i64) {
    let word = |b: &[u8]| {
        let b = [b[0], b[1], b[2], b[3]];
        if big_endian {
            u32::from_be_bytes(b)
        } else {
            u32::from_le_bytes(b)
        }
    };
    let (sec, nanosec) = (word(&time[..4]) as i32, word(&time[4..]));
    if sec == 0 && nanosec == 0 {
        return;
    }
    let nanos = i128::from(sec) * NANOS_PER_SEC + i128::from(nanosec) + i128::from(offset);
    let Ok(sec) = i32::try_from(nanos.div_euclid(NANOS_PER_SEC)) else {
        return;
    };
    let nanosec = nanos.rem_euclid(NANOS_PER_SEC) as u32;
    let bytes = |v: u32| {
        if big_endian {
            v.to_be_bytes()
        } else {
            v.to_le_bytes()
        }
    };
    time[..4].copy_from_slice(&bytes(sec as u32));
    time[4..].copy_from_slice(&bytes(nanosec));
}

struct Cursor<'a> {
    data: &'a [u8],
    at: usize,
    big_endian: bool,
    times: Vec<usize>,
    /// Elements that may still be walked.
    elements: usize,
}

impl Cursor<'_> {
    fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.at)
    }

    fn align(&mut self, size: usize) {
        self.at = self.at.next_multiple_of(size);
    }

    fn skip(&mut self, bytes: usize) -> Option<()> {
        let at = self.at.checked_add(bytes)?;
        if at > self.data.len() {
            return None;
        }
        self.at = at;
        Some(())
    }

    fn length(&mut self) -> Option<usize> {
        self.align(4);
        let at = self.at;
        self.skip(4)?;
        let bytes = self.data[at..at + 4].try_into().ok()?;
        let length = if self.big_endian {
            u32::from_be_bytes(bytes)
        } else {
            u32::from_le_bytes(bytes)
        };
        usize::try_from(length).ok()
    }
}

/// Definition text of each type by its `package/Name`.
struct Definitions<'a>(HashMap<String, Vec<&'a str>>);

impl<'a> Definitions<'a> {
    fn split(name: &str, definition: &'a str) -> Self {
        let mut types = HashMap::new();
        let mut current = short_name(name);
        types.insert(current.clone(), Vec::new());
        for line in definition.lines() {
            let line = line.split('#').next().unwrap_or_default().trim();
            if line.len() >= 3 && line.bytes().all(|b| b == b'=') {
                continue;
            }
            if let Some(name) = line.strip_prefix("MSG:") {
                current = short_name(name.trim());
                types.insert(current.clone(), Vec::new());
            } else if let Some(lines) = types.get_mut(&current) {
                lines.push(line);
            }
        }
        Self(types)
    }

    /// Whether the definition of `name` has no fields or constants.
    fn is_empty(&self, name: &str) -> bool {
        self.0
            .get(name)
            .is_none_or(|lines| lines.iter().all(|line| line.is_empty()))
    }
}

/// `package/Name` of a type that may be written `package/msg/Name`.
fn short_name(name: &str) -> String {
    name.replacen("/msg/", "/", 1)
}

struct Builder<'a> {
    definitions: &'a Definitions<'a>,
    types: Vec<Type>,
    ids: HashMap<String, usize>,
    open: Vec<String>,
}

impl Builder<'_> {
    /// Adds the type `name` and those it contains. Returns `None` when a
    /// definition is missing, a type contains itself or the types are nested
    /// deeper than [`MAX_DEPTH`].
    fn build(&mut self, name: &str) -> Option<usize> {
        if let Some(id) = self.ids.get(name) {
            return Some(*id);
        }
        if self.open.len() == MAX_DEPTH || self.open.iter().any(|open| open == name) {
            return None;
        }
        self.open.push(name.to_owned());
        let mut fields = Vec::new();
        if name == "builtin_interfaces/Duration" {
            let kind = Kind::Number(4);
            let count = Count::Fixed(2);
            fields.push(Field { kind, count });
        } else {
            for line in self.definitions.0.get(name)? {
                fields.extend(self.field(name, line)?);
            }
        }
        if fields.is_empty() {
            let kind = Kind::Number(1);
            let count = Count::Fixed(1);
            fields.push(Field { kind, count });
        }
        self.open.pop();
        let id = self.types.len();
        let min_size = fields.iter().fold(0usize, |total, field| {
            let size = match field.count {
                Count::Fixed(count) => count.saturating_mul(min_size(&self.types, field.kind)),
                Count::Sequence => 4,
            };
            total.saturating_add(size)
        });
        let has_time = fields.iter().any(|f| has_time(&self.types, f.kind));
        let depth = 1 + fields
            .iter()
            .map(|field| match field.kind {
                Kind::Struct(id) => self.types[id].depth,
                _ => 0,
            })
            .max()
            .unwrap_or(0);
        if depth > MAX_DEPTH {
            return None;
        }
        self.types.push(Type {
            fields,
            min_size,
            has_time,
            depth,
        });
        self.ids.insert(name.to_owned(), id);
        Some(id)
    }

    /// The field of the type `owner` on `line`, `Some(None)` for a constant or a blank line and
    /// `None` when the line cannot be read.
    fn field(&mut self, owner: &str, line: &str) -> Option<Option<Field>> {
        let mut words = line.split_whitespace();
        let Some(declared) = words.next() else {
            return Some(None);
        };
        let name = words.next()?;
        if name.contains('=') || words.next().is_some_and(|w| w.starts_with('=')) {
            return Some(None);
        }
        let (base, count) = match declared.split_once('[') {
            None => (declared, Count::Fixed(1)),
            Some((base, size)) => match size.strip_suffix(']')? {
                "" => (base, Count::Sequence),
                bound if bound.starts_with("<=") => (base, Count::Sequence),
                size => {
                    let size = size.parse().ok()?;
                    if !(1..=MAX_ARRAY).contains(&size) {
                        return None;
                    }
                    (base, Count::Fixed(size))
                }
            },
        };
        let kind = match base.split("<=").next().unwrap_or_default() {
            "bool" | "byte" | "char" | "int8" | "uint8" => Kind::Number(1),
            "int16" | "uint16" => Kind::Number(2),
            "int32" | "uint32" | "float32" => Kind::Number(4),
            "int64" | "uint64" | "float64" => Kind::Number(8),
            "string" => Kind::Text,
            "wstring" => Kind::WideText,
            "Header" => Kind::Struct(self.build("std_msgs/Header")?),
            other => {
                let package = owner.split('/').next().unwrap_or_default();
                let declared = if other.contains('/') {
                    short_name(other)
                } else {
                    format!("{package}/{other}")
                };
                if declared != "builtin_interfaces/Time" {
                    Kind::Struct(self.build(&declared)?)
                } else if OTHER_TIMES.contains(&(owner, name)) {
                    Kind::OtherTime
                } else {
                    Kind::Time
                }
            }
        };
        Some(Some(Field { kind, count }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{channel, channel_with_schema_id, warnings, HEADER_DEFINITION};
    use edgefirst_schemas::{
        builtin_interfaces::Time, foxglove_msgs::FoxgloveCompressedVideo, sensor_msgs::Image,
    };

    const OFFSET: i64 = 86_400_750_000_000;
    const SECOND: i64 = 1_000_000_000;
    const LEAF_TIME: &str = "builtin_interfaces/Time end";

    fn time(sec: i32, nanosec: u32) -> Time {
        Time { sec, nanosec }
    }

    /// Little-endian CDR writer.
    struct Cdr(Vec<u8>);

    impl Cdr {
        fn new() -> Self {
            Self(vec![0, 1, 0, 0])
        }
        fn pad(mut self, size: usize) -> Self {
            while !(self.0.len() - 4).is_multiple_of(size) {
                self.0.push(0);
            }
            self
        }
        fn u8(mut self, v: u8) -> Self {
            self.0.push(v);
            self
        }
        fn u32(self, v: u32) -> Self {
            let mut s = self.pad(4);
            s.0.extend(v.to_le_bytes());
            s
        }
        fn f64(self, v: f64) -> Self {
            let mut s = self.pad(8);
            s.0.extend(v.to_le_bytes());
            s
        }
        fn text(self, v: &str) -> Self {
            let mut s = self.u32(v.len() as u32 + 1);
            s.0.extend(v.as_bytes());
            s.0.push(0);
            s
        }
        fn header(self, sec: u32, nanosec: u32) -> Self {
            self.u32(sec).u32(nanosec).text("map")
        }
    }

    fn shifted(name: &str, definition: &str, data: Vec<u8>, offset: i64) -> Vec<u8> {
        let mut data = data;
        let channel = channel("/topic", name, definition);
        Restamper::default().shift(&channel, &mut data, offset);
        data
    }

    #[test]
    fn a_header_stamp_is_shifted() {
        let definition = format!("std_msgs/Header header\nuint8[] data\n{HEADER_DEFINITION}");
        let message = |sec, nanosec| Cdr::new().header(sec, nanosec).u32(2).u8(7).u8(8).0;
        assert_eq!(
            shifted(
                "a_msgs/msg/A",
                &definition,
                message(100, 500_000_000),
                OFFSET
            ),
            message(86_501, 250_000_000)
        );
        assert_eq!(
            shifted(
                "a_msgs/msg/A",
                &definition,
                message(86_501, 250_000_000),
                -OFFSET
            ),
            message(100, 500_000_000)
        );
    }

    #[test]
    fn stamps_inside_sequences_are_shifted() {
        let definition = format!(
            "std_msgs/Header header\n\
             geometry_msgs/PoseStamped[] poses\n\
             ===\nMSG: geometry_msgs/PoseStamped\n\
             std_msgs/Header header\nPose pose\n\
             ===\nMSG: geometry_msgs/Pose\n\
             float64 x\nfloat64 y\n{HEADER_DEFINITION}"
        );
        let message = |sec| {
            Cdr::new()
                .header(sec, 1)
                .u32(2)
                .header(sec, 2)
                .f64(1.0)
                .f64(2.0)
                .header(sec, 3)
                .f64(3.0)
                .f64(4.0)
                .0
        };
        assert_eq!(
            shifted("nav_msgs/msg/Path", &definition, message(10), 5_000_000_000),
            message(15)
        );
    }

    #[test]
    fn fields_of_every_kind_are_stepped_over() {
        let definition = "\
            # comment\n\
            uint8 KIND=1\n\
            uint8 OTHER = 2\n\
            string NAME=\"a # b\"\n\
            bool flag\n\
            float64 value 1.5\n\
            int16[3] fixed\n\
            string<=8[<=4] names\n\
            builtin_interfaces/Duration took\n\
            Nothing nothing\n\
            builtin_interfaces/msg/Time created  # when\n\
            uint32 last\n\
            ===\nMSG: a_msgs/Nothing\n";
        let message = |sec| {
            Cdr::new()
                .u8(1)
                .f64(1.5)
                .u8(1)
                .u8(0)
                .u8(2)
                .u8(0)
                .u8(3)
                .u8(0)
                .u32(2)
                .text("ab")
                .text("cde")
                .u32(9)
                .u32(9)
                .u8(0)
                .u32(sec)
                .u32(4)
                .u32(77)
                .0
        };
        assert_eq!(
            shifted("a_msgs/msg/A", definition, message(1), 2_000_000_000),
            message(3)
        );
    }

    #[test]
    fn zero_times_stay_zero() {
        let definition = format!("std_msgs/Header header\n{HEADER_DEFINITION}");
        let message = Cdr::new().header(0, 0).0;
        assert_eq!(
            shifted("a_msgs/msg/A", &definition, message.clone(), OFFSET),
            message
        );
    }

    #[test]
    fn messages_that_do_not_fit_are_unchanged() {
        let definition =
            format!("std_msgs/Header header\nstd_msgs/Header[] more\n{HEADER_DEFINITION}");
        for message in [
            vec![],
            vec![0, 1],
            Cdr::new().u32(1).0,
            Cdr::new().header(1, 1).u32(u32::MAX).0,
            vec![0, 9, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0],
        ] {
            assert_eq!(
                shifted("a_msgs/msg/A", &definition, message.clone(), OFFSET),
                message
            );
        }
    }

    #[test]
    fn unreadable_definitions_have_no_layout() {
        for definition in [
            "Missing field\n",
            "A again\n",
            "uint8\n",
            "uint8[x] data\n",
            "uint8[4 data\n",
        ] {
            assert!(Layout::parse("a_msgs/msg/A", definition).is_none());
        }
    }

    #[test]
    fn messages_of_other_encodings_are_unchanged() {
        let definition = format!("std_msgs/Header header\n{HEADER_DEFINITION}");
        let mut channel = channel("/topic", "a_msgs/msg/A", &definition);
        channel.message_encoding = "json".into();
        let message = Cdr::new().header(1, 1).0;
        let mut data = message.clone();
        Restamper::default().shift(&channel, &mut data, OFFSET);
        assert_eq!(data, message);
    }

    #[test]
    fn big_endian_messages_are_shifted() {
        let mut time = [0, 0, 0, 1, 0, 0, 0, 2];
        shift_time(&mut time, true, 3_000_000_000);
        assert_eq!(time, [0, 0, 0, 4, 0, 0, 0, 2]);
    }

    #[test]
    fn messages_from_the_schema_library_are_shifted() {
        let mut image = Vec::new();
        Image::builder()
            .stamp(time(100, 1))
            .frame_id("camera")
            .height(1)
            .width(2)
            .encoding("mono8")
            .step(2)
            .data(&[1, 2])
            .encode_into_vec(&mut image)
            .unwrap();
        let definition = format!(
            "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\n\
             uint8 is_bigendian\nuint32 step\nuint8[] data\n{HEADER_DEFINITION}"
        );
        let data = shifted("sensor_msgs/msg/Image", &definition, image, 5_000_000_000);
        let image = Image::<&[u8]>::from_cdr(&data).unwrap();
        assert_eq!(image.stamp(), time(105, 1));
        assert_eq!(image.data(), [1, 2]);

        let video = Cdr::new().u32(7).u32(8).text("camera").u32(1).u8(0xAA);
        let video = video.text("h264").0;
        let definition =
            "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format\n";
        let data = shifted(
            "foxglove_msgs/msg/CompressedVideo",
            definition,
            video,
            5_000_000_000,
        );
        let video = FoxgloveCompressedVideo::<&[u8]>::from_cdr(&data).unwrap();
        assert_eq!(video.stamp(), time(12, 8));
        assert_eq!(video.format(), "h264");
    }
    /// Runs `check` on its own thread and fails when it takes over 5 s.
    fn at_once(check: impl FnOnce() + Send + 'static) {
        let (done, finished) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            check();
            let _ = done.send(());
        });
        finished
            .recv_timeout(std::time::Duration::from_secs(5))
            .expect("the check panicked or did not finish");
    }

    /// A root type and `depth` nested ones, each holding the next `width`
    /// times. The innermost holds `leaf`.
    fn nested(depth: usize, width: usize, leaf: &str) -> String {
        let mut definition = "T1 a\n".repeat(width);
        for level in 1..=depth {
            let field = if level == depth {
                format!("{leaf}\n")
            } else {
                format!("T{} a\n", level + 1).repeat(width)
            };
            definition += &format!("===\nMSG: a_msgs/T{level}\n{field}");
        }
        definition
    }

    #[test]
    fn a_count_larger_than_the_message_is_refused() {
        at_once(|| {
            for field in ["string[] names", "std_msgs/Header[] more", "Nothing[] none"] {
                let definition = format!(
                    "std_msgs/Header header\n{field}\nbuiltin_interfaces/Time end\n\
                     {HEADER_DEFINITION}===\nMSG: a_msgs/Nothing\n"
                );
                for count in [100, u32::MAX] {
                    let message = Cdr::new().header(1, 1).u32(count).u32(1).u32(1).0;
                    assert_eq!(
                        shifted("a_msgs/msg/A", &definition, message.clone(), OFFSET),
                        message,
                        "{field}"
                    );
                }
            }
        });
    }

    #[test]
    fn arrays_of_a_type_without_size_have_no_layout() {
        at_once(|| {
            for field in ["Nil[] a", "Nil[4000000000] a", "Nil[4] a"] {
                let definition = format!(
                    "{field}\nbuiltin_interfaces/Time end\n===\nMSG: a_msgs/Nil\nuint8[0] none\n"
                );
                assert!(
                    Layout::parse("a_msgs/msg/A", &definition).is_none(),
                    "{field}"
                );
                let message = Cdr::new().u32(u32::MAX).u32(1).u32(1).0;
                assert_eq!(
                    shifted("a_msgs/msg/A", &definition, message.clone(), OFFSET),
                    message
                );
            }
        });
    }

    #[test]
    fn oversized_fixed_arrays_have_no_layout() {
        let layout = |size: usize| {
            Layout::parse(
                "a_msgs/msg/A",
                &format!("uint8[{size}] a\nbuiltin_interfaces/Time end\n"),
            )
        };
        assert!(layout(MAX_ARRAY).is_some());
        assert!(layout(MAX_ARRAY + 1).is_none());
    }

    #[test]
    fn the_elements_walked_per_message_are_limited() {
        let definition = "string[] names\nbuiltin_interfaces/Time end\n";
        let message = |count: usize| {
            let mut data = Cdr::new().u32(count as u32).0;
            data.resize(data.len() + 4 * count, 0);
            data.extend([1, 0, 0, 0, 1, 0, 0, 0]);
            data
        };
        let within = message(MAX_ELEMENTS - 1);
        assert_ne!(
            shifted("a_msgs/msg/A", definition, within.clone(), OFFSET),
            within
        );
        let beyond = message(MAX_ELEMENTS);
        assert_eq!(
            shifted("a_msgs/msg/A", definition, beyond.clone(), OFFSET),
            beyond
        );
    }

    #[test]
    fn deeply_nested_types_have_no_layout() {
        at_once(|| {
            let leaf = "builtin_interfaces/Time end";
            let parse = |depth| Layout::parse("a_msgs/msg/A", &nested(depth, 1, leaf));
            assert!(parse(MAX_DEPTH - 1).is_some());
            assert!(parse(MAX_DEPTH).is_none());
            assert!(parse(50_000).is_none());
        });
    }

    #[test]
    fn nesting_through_types_read_before_is_limited() {
        let definition = |levels: usize| {
            let fields: String = (1..=levels).map(|n| format!("T{n}[] a{n}\n")).collect();
            let types: String = (2..=levels)
                .map(|n| format!("===\nMSG: a_msgs/T{n}\nT{}[] a\n", n - 1))
                .collect();
            format!("{fields}{LEAF_TIME}\n===\nMSG: a_msgs/T1\nuint8 a\n{types}")
        };
        assert!(Layout::parse("a_msgs/msg/A", &definition(MAX_DEPTH - 1)).is_some());
        assert!(Layout::parse("a_msgs/msg/A", &definition(MAX_DEPTH)).is_none());
        assert!(Layout::parse("a_msgs/msg/A", &definition(5000)).is_none());
    }

    #[test]
    fn a_message_that_is_a_time_is_shifted() {
        let definition = "int32 sec\nuint32 nanosec\n";
        assert_eq!(
            shifted(
                "builtin_interfaces/msg/Time",
                definition,
                Cdr::new().u32(1).u32(5).0,
                86_400 * SECOND
            ),
            Cdr::new().u32(86_401).u32(5).0
        );
    }

    #[test]
    fn times_below_types_shared_at_every_level_are_shifted() {
        const WIDTH: usize = 4;
        let depth = MAX_DEPTH - 1;
        at_once(move || {
            for (leaf, leaf_has_time) in [("uint32[2] end", false), (LEAF_TIME, true)] {
                let definition = nested(depth, WIDTH, leaf).replace(" a\n", "[] a\n");
                let definition = definition.replacen("===\n", &format!("{LEAF_TIME}\n===\n"), 1);
                let message = |leaf_sec, sec| {
                    let mut data = Cdr::new();
                    for _ in 0..depth {
                        data = data.u32(1);
                    }
                    data = data.u32(leaf_sec).u32(5);
                    for _ in 0..depth * (WIDTH - 1) {
                        data = data.u32(0);
                    }
                    data.u32(sec).u32(5).0
                };
                let leaf_sec = if leaf_has_time { 86_401 } else { 1 };
                assert_eq!(
                    shifted("a_msgs/msg/A", &definition, message(1, 2), 86_400 * SECOND),
                    message(leaf_sec, 86_402),
                    "{leaf}"
                );
            }
        });
    }

    #[test]
    fn sizes_of_types_shared_at_every_level_are_added_up() {
        at_once(|| {
            let definition = nested(MAX_DEPTH - 1, 4, "uint8 end");
            let definition = definition.replacen("===\n", &format!("{LEAF_TIME}\n===\n"), 1);
            let layout = Layout::parse("a_msgs/msg/A", &definition).unwrap();
            let sizes: Vec<_> = layout.types.iter().map(|t| t.min_size).collect();
            let expected: Vec<_> = (0..MAX_DEPTH as u32 - 1).map(|n| 4usize.pow(n)).collect();
            assert_eq!(sizes[..expected.len()], expected);
        });
    }

    #[test]
    fn a_topic_that_does_not_match_is_reported_once() {
        let definition = format!("std_msgs/Header header\n{HEADER_DEFINITION}");
        let mut restamper = Restamper::default();
        let logged = warnings(|| {
            for topic in ["/a", "/b"] {
                let channel = channel(topic, "a_msgs/msg/A", &definition);
                for _ in 0..3 {
                    restamper.shift(&channel, &mut [0, 1, 0, 0], OFFSET);
                }
            }
        });
        assert_eq!(logged.len(), 2, "{logged:?}");
        assert!(logged[0].contains("/a") && logged[1].contains("/b"));
    }

    #[test]
    fn messages_without_a_definition_are_reported_and_unchanged() {
        let message = Cdr::new().header(1, 1).0;
        for definition in ["", " \n\n", "# a comment\n", "Unknown x\n"] {
            let channel = channel("/a", "a_msgs/msg/A", definition);
            let mut restamper = Restamper::default();
            let mut data = message.clone();
            let logged = warnings(|| {
                restamper.shift(&channel, &mut data, OFFSET);
                restamper.shift(&channel, &mut data, OFFSET);
            });
            assert_eq!(logged.len(), 1, "{definition:?}: {logged:?}");
            assert!(logged[0].contains("a_msgs/msg/A"));
            assert_eq!(data, message);
        }
        let mut channel = channel("/a", "a_msgs/msg/A", "");
        channel.schema = None;
        let mut data = message.clone();
        let logged = warnings(|| Restamper::default().shift(&channel, &mut data, OFFSET));
        assert_eq!(logged.len(), 1, "{logged:?}");
        assert_eq!(data, message);
    }

    #[test]
    fn schemas_with_one_name_keep_their_own_layouts() {
        let end = "builtin_interfaces/Time end\n";
        let stamped = channel_with_schema_id(1, "/a", "a_msgs/msg/A", end);
        let named = channel_with_schema_id(2, "/b", "a_msgs/msg/A", &format!("string name\n{end}"));
        let text = channel_with_schema_id(3, "/c", "a_msgs/msg/A", "string name\n");
        let mut restamper = Restamper::default();
        let mut shifted = |channel: &Channel, mut data: Vec<u8>| {
            restamper.shift(channel, &mut data, 86_400 * SECOND);
            data
        };
        assert_eq!(
            shifted(&stamped, Cdr::new().u32(1).u32(5).0),
            Cdr::new().u32(86_401).u32(5).0
        );
        assert_eq!(
            shifted(&named, Cdr::new().text("abc").u32(1).u32(5).0),
            Cdr::new().text("abc").u32(86_401).u32(5).0
        );
        let message = Cdr::new().text("abc").0;
        assert_eq!(shifted(&text, message.clone()), message);
    }

    #[test]
    fn times_that_are_not_stamps_are_kept() {
        for (name, field) in OTHER_TIMES {
            let definition = format!(
                "std_msgs/Header header\nbuiltin_interfaces/Time {field}\nint16 last\n\
                 {HEADER_DEFINITION}"
            );
            let message = |sec, other| {
                let data = Cdr::new().header(sec, 5).u32(other).u32(8);
                data.u8(1).u8(0).0
            };
            assert_eq!(
                shifted(name, &definition, message(1, 7), 86_400 * SECOND),
                message(86_401, 7),
                "{name} {field}"
            );
            assert_eq!(
                shifted("a_msgs/msg/A", &definition, message(1, 7), 86_400 * SECOND),
                message(86_401, 86_407)
            );
        }
    }

    #[test]
    fn a_big_endian_message_is_shifted() {
        let definition = format!(
            "std_msgs/Header header\nuint8 flag\nfloat64[] values\nstring[] names\n\
             builtin_interfaces/Time end\n{HEADER_DEFINITION}"
        );
        let message = |sec: u32| {
            let mut data = vec![0, 0, 0, 0];
            let mut put = |bytes: &[u8]| data.extend_from_slice(bytes);
            put(&sec.to_be_bytes());
            put(&5u32.to_be_bytes());
            put(&4u32.to_be_bytes());
            put(b"map\0");
            put(&[9, 0, 0, 0]);
            put(&2u32.to_be_bytes());
            put(&1.5f64.to_be_bytes());
            put(&2.5f64.to_be_bytes());
            put(&1u32.to_be_bytes());
            put(&3u32.to_be_bytes());
            put(b"ab\0\0");
            put(&(sec + 1).to_be_bytes());
            put(&6u32.to_be_bytes());
            data
        };
        assert_eq!(
            shifted("a_msgs/msg/A", &definition, message(1), 86_400 * SECOND),
            message(86_401)
        );
    }
}
