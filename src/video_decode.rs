// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! H.264 (VPU) and JPEG (hal codec) decoders for the replay pipeline.
//!
//! H.264 frames are surfaced directly as `videostream::Frame` — the caller
//! publishes the decoder-native NV12 buffer as `CameraFrame` on
//! `camera/frame` and optionally
//! converts to RGBA via the hal `ImageProcessor` for `camera/image`.
//!
//! JPEG frames are decoded by `edgefirst_codec::ImageDecoder` directly into
//! a pre-allocated NV12 dma-buf tensor ring — no host-side intermediate,
//! no memcpy.

use edgefirst_codec::{peek_info, DecodeOptions, ImageDecoder, ImageLoad};
use edgefirst_hal::image::ImageProcessor;
use edgefirst_hal::tensor::{DType, PixelFormat, TensorDyn};
use edgefirst_schemas::builtin_interfaces::Time;
use log::{error, info, trace, warn};
use nix::sys::stat::fstat;
use std::{
    collections::VecDeque,
    error::Error,
    os::fd::BorrowedFd,
    thread::sleep,
    time::{Duration, Instant},
};
use videostream::decoder::{CodecBackend, DecodeReturnCode, Decoder, DecoderCodec};
use videostream::encoder::VSLRect;
use videostream::frame::Frame;

const JPEG_RING_DEPTH: usize = 4;

/// Messages with a picture that the decoder takes in a row without returning
/// one before it gets a kept buffer back.
const STARVED_AFTER: usize = 3;

/// Pictures after the decoder got kept buffers back within which it gets some
/// back again only for want of buffers.
const STARVED_AGAIN_WITHIN: usize = 8;

/// Time that the decoder fails to take data before it gets a kept buffer back.
const STALLED_AFTER: Duration = Duration::from_millis(100);

/// What is known about a picture from its video message.
#[derive(Debug, Clone, Copy)]
pub struct Origin {
    pub stamp: Time,
    /// Playback time at which the picture is published.
    pub due: i128,
    /// Recorded time of the picture, in nanoseconds since the UNIX epoch.
    pub time: u64,
}

/// A decoded picture that was not published yet.
pub struct Picture {
    pub frame: Frame,
    pub origin: Origin,
    pub frame_id: String,
}

/// A published frame that the decoder does not get back yet.
struct Kept {
    frame: Frame,
    inode: Option<u64>,
}

impl Kept {
    fn new(frame: Frame) -> Self {
        let inode = inode(&frame);
        Self { frame, inode }
    }

    /// Gives the buffer back to the decoder, unless the decoder has replaced
    /// its buffers.
    fn release(self) {
        if self.inode != inode(&self.frame) {
            std::mem::forget(self.frame);
        }
    }
}

/// Inode of the buffer that the descriptor of `frame` refers to.
fn inode(frame: &Frame) -> Option<u64> {
    let fd = frame.handle().ok().filter(|fd| *fd >= 0)?;
    // SAFETY: the descriptor is only used for one call that fails when it is
    // closed.
    let fd = unsafe { BorrowedFd::borrow_raw(fd) };
    fstat(fd).ok().map(|stat| stat.st_ino)
}

pub struct VideoDecoder {
    kept: VecDeque<Kept>,
    max_kept: usize,
    /// Kept buffers that the decoder got back since it last returned a picture.
    released: usize,
    /// Whether a key frame was sent since a message without a picture returned.
    had_key_frame: bool,
    /// Value of `frame_count` when the decoder last went on after it got kept
    /// buffers back.
    resumed_at: Option<usize>,
    decoder: Decoder,
    last_data: Vec<u8>,
    /// Messages ignored in this pass while waiting for a key frame.
    ignored: usize,
    needs_key_frame: bool,
    has_failed: bool,
    pictures: Pictures<Origin>,
    visible_logged: bool,
    pub frame_count: usize,
}

impl Drop for VideoDecoder {
    /// Leaves the kept buffers to be freed with the decoder.
    fn drop(&mut self) {
        for kept in self.kept.drain(..) {
            std::mem::forget(kept.frame);
        }
    }
}

impl VideoDecoder {
    /// Opens the H.264 decoder of `backend`, which does not write to the
    /// buffers of the last `max_kept` pictures given to [`Self::keep`].
    pub fn new(backend: CodecBackend, max_kept: usize) -> Result<Self, Box<dyn Error>> {
        Ok(VideoDecoder {
            kept: VecDeque::new(),
            max_kept,
            released: 0,
            had_key_frame: false,
            resumed_at: None,
            decoder: Decoder::create_ex(DecoderCodec::H264, 30, backend)?,
            last_data: Vec::new(),
            ignored: 0,
            needs_key_frame: true,
            has_failed: false,
            pictures: Pictures::new(most_held(backend)),
            visible_logged: false,
            frame_count: 0,
        })
    }

    /// Number of pictures that are kept. It gets smaller, down to 1, when the
    /// decoder needs their buffers.
    pub fn max_kept(&self) -> usize {
        self.max_kept
    }

    /// Keeps a published `frame` of this decoder, so that its buffer is not
    /// written to until [`Self::max_kept`] more are published, or until the
    /// decoder stops for want of buffers.
    pub fn keep(&mut self, frame: Frame) {
        self.kept.push_back(Kept::new(frame));
        while self.kept.len() > self.max_kept {
            if let Some(kept) = self.kept.pop_front() {
                kept.release();
            }
        }
    }

    fn release_oldest(&mut self) {
        if let Some(kept) = self.kept.pop_front() {
            kept.release();
            self.released += 1;
        }
    }

    /// Keeps fewer pictures when the decoder went on after it got buffers back,
    /// without a key frame in between or for the second time within
    /// [`STARVED_AGAIN_WITHIN`] pictures.
    fn resume(&mut self) {
        let released = std::mem::take(&mut self.released);
        let had_key_frame = std::mem::take(&mut self.had_key_frame);
        if released == 0 {
            return;
        }
        let last = self.resumed_at.replace(self.frame_count);
        let is_again = last.is_some_and(|last| self.frame_count - last <= STARVED_AGAIN_WITHIN);
        let max_kept = self.max_kept.saturating_sub(released).max(1);
        if (had_key_frame && !is_again) || max_kept == self.max_kept {
            return;
        }
        warn!(
            "The video decoder needs more buffers: published pictures stay intact for {max_kept} \
             more instead of {}, so a model has less time to read them",
            self.max_kept
        );
        self.max_kept = max_kept;
    }

    /// Drops input that was not decoded and pictures that were not returned,
    /// and ignores messages until the next one with a key frame.
    pub fn start_pass(&mut self) {
        self.pictures.start_pass();
        self.last_data.clear();
        self.released = 0;
        self.had_key_frame = false;
        self.ignored = 0;
        self.needs_key_frame = true;
    }

    /// Logs a warning when the messages of this pass had no key frame, or when
    /// the decoder lost too many pictures to be used for another pass.
    pub fn end_pass(&self) {
        if self.needs_key_frame && self.ignored > 0 && !self.pictures.is_paused() {
            warn!(
                "No key frame in {} H.264 messages, which are published without pictures. \
                 Decoding needs an Annex B stream with an IDR frame or a sequence parameter set",
                self.ignored
            );
        }
        if self.pictures.too_many() && !self.pictures.is_paused() {
            warn!(
                "{} pictures did not come out of the video decoder, which is not used for \
                 another loop",
                self.pictures.waiting()
            );
        }
    }

    /// Whether the decoder failed, or lost too many pictures to be used for
    /// another pass.
    pub fn needs_replacement(&self) -> bool {
        self.has_failed || self.pictures.is_paused() || self.pictures.too_many()
    }

    /// Visible (post-crop) frame rectangle as reported by the H264 decoder.
    /// Only valid after the first frame has decoded.
    pub fn crop(&self) -> Result<VSLRect, Box<dyn Error>> {
        Ok(self.decoder.crop()?)
    }

    /// Decode one H264 message with `origin` and return the next NV12 picture,
    /// if any, with its origin. There is none before the first key frame of a
    /// pass, or after a failure.
    ///
    /// The origin is that of the message as many pictures back as the decoder
    /// held when it held the fewest, not counting pictures of an earlier pass.
    /// It is the picture's own, except that:
    ///
    /// - For a picture that was in the decoder when it lost others, it is late
    ///   by the lost ones.
    /// - While the decoder holds more pictures than before, it is late by the
    ///   extra ones.
    /// - Once the decoder holds fewer pictures after it lost some, it is early
    ///   by the difference, up to the number lost.
    /// - When pictures were lost before the decoder returned its first one, it
    ///   is early by as many, and by the messages that were ignored in between.
    ///   It is never from more pictures back than the decoder can hold.
    /// - After a message with several pictures, which counts as one, it is late
    ///   by the others while they are in the decoder. The next pass then starts
    ///   with as many pictures of this one, which have stamps of that pass or
    ///   are not returned when it has none yet.
    /// - For a picture that the decoder returns again or out of order, in a
    ///   damaged stretch of the video, it is that of another picture.
    ///
    /// The third and fourth last for as long as the decoder is used, and the
    /// second and fifth can. That can be the whole run.
    ///
    /// The `Frame` borrows a buffer from the VPU pool. The decoder can write to
    /// the buffer once the frame is dropped: pass it to [`Self::keep`] when it
    /// was published.
    ///
    /// When the decoder returns nothing for more messages than it can hold,
    /// messages are ignored until the next key frame. When it returns nothing
    /// after that either, it has failed.
    ///
    /// `decode_frame` is transiently fallible: the V4L2 m2m OUTPUT queue
    /// can be momentarily full and the backend returns an `Io("Decoder Error")`
    /// until a slot frees up. We retry the same data on error, sleeping
    /// briefly between attempts, matching the camera-service replay pattern.
    ///
    /// # Errors
    ///
    /// When the decoder still fails after the last attempt. It is not used
    /// again.
    pub fn decode_h264_msg(
        &mut self,
        data: &[u8],
        origin: Origin,
    ) -> Result<Option<(Frame, Origin)>, Box<dyn Error>> {
        if self.has_failed {
            return Ok(None);
        }
        let frame = self.decode(data, origin)?;
        if frame.is_none() && self.pictures.silence() >= STARVED_AFTER {
            self.release_oldest();
        }
        if self.pictures.is_silent() {
            if self.pictures.pause() {
                warn!("The video decoder returned nothing, waiting for the next key frame");
                self.last_data.clear();
                self.needs_key_frame = true;
            } else {
                error!(
                    "The video decoder returned no picture, H.264 is published without \
                     pictures for the rest of this loop"
                );
                self.has_failed = true;
            }
        }
        Ok(frame)
    }

    fn decode(
        &mut self,
        data: &[u8],
        origin: Origin,
    ) -> Result<Option<(Frame, Origin)>, Box<dyn Error>> {
        const MAX_RETRIES: usize = 20;
        const MAX_RETRY_TIME: Duration = Duration::from_secs(1);
        const RETRY_SLEEP: Duration = Duration::from_millis(5);

        if self.needs_key_frame && !starts_decoding(data) {
            if !self.pictures.is_paused() {
                self.ignored += 1;
            }
            return Ok(None);
        }
        self.needs_key_frame = false;
        let is_waiting = self.pictures.silence() > 0 || self.pictures.is_paused();
        if is_waiting && starts_decoding(data) {
            self.had_key_frame = true;
        }
        if has_picture(data) {
            self.pictures.add(origin);
        }
        self.last_data.extend_from_slice(data);
        let mut consumed = 0;
        let mut retries = 0;
        let mut progress = Instant::now();
        let mut released = progress;

        while consumed < self.last_data.len() {
            let slice = &self.last_data[consumed..];
            match self.decoder.decode_frame(slice) {
                Ok((ret, used, frame)) => {
                    consumed += used;
                    if used > 0 {
                        self.pictures.send();
                    }
                    retries = 0;
                    progress = Instant::now();
                    released = progress;
                    trace!(
                        "decode_frame consumed {used} ({consumed}/{})",
                        self.last_data.len()
                    );

                    if ret == DecodeReturnCode::Initialized && !self.visible_logged {
                        let crop = self.decoder.crop()?;
                        info!("Video dimensions are: {}x{}", crop.width(), crop.height());
                        self.visible_logged = true;
                    }

                    if let Some(f) = frame {
                        self.frame_count += 1;
                        self.resume();
                        let Some(origin) = self.pictures.returned() else {
                            continue;
                        };
                        self.last_data.drain(..consumed);
                        return Ok(Some((f, origin)));
                    }

                    if used == 0 {
                        // No frame and no progress — need more input.
                        break;
                    }
                }
                Err(e) => {
                    retries += 1;
                    if retries > MAX_RETRIES || progress.elapsed() > MAX_RETRY_TIME {
                        warn!("Persistent decoder error after {retries} retries: {e:?}");
                        self.has_failed = true;
                        return Err(Box::new(e));
                    }
                    if released.elapsed() >= STALLED_AFTER {
                        self.release_oldest();
                        released = Instant::now();
                    }
                    sleep(RETRY_SLEEP);
                }
            }
        }

        self.last_data.drain(..consumed);
        Ok(None)
    }
}

/// Most pictures that the decoder of libvideostream holds.
fn most_held(backend: CodecBackend) -> usize {
    const V4L2_INPUT_BUFFERS: usize = 4;
    const V4L2_PICTURE_BUFFERS: usize = 8;
    /// Reference pictures of H.264, the current picture and two more.
    const HANTRO_PICTURE_BUFFERS: usize = 16 + 1 + 2;
    match backend {
        CodecBackend::Hantro => HANTRO_PICTURE_BUFFERS,
        _ => V4L2_INPUT_BUFFERS + V4L2_PICTURE_BUFFERS,
    }
}

/// Published pictures that are kept intact at first. The Hantro library has two
/// buffers more than the decoder asks for.
pub fn most_kept(backend: CodecBackend) -> usize {
    match backend {
        CodecBackend::Hantro => 2,
        _ => 3,
    }
}

/// Counts the pictures that the decoder has not returned, and finds the origins
/// of those that it returns.
struct Pictures<T> {
    most_held: usize,
    /// Pictures in data that the decoder has not taken.
    unsent: usize,
    sent: usize,
    /// How many of the next pictures belong to an earlier pass.
    old: usize,
    /// Pictures added since one was returned or a pause started.
    silence: usize,
    is_paused: bool,
    /// Origins of the last pictures added in this pass, without those dropped
    /// unsent.
    origins: VecDeque<T>,
    /// Fewest pictures waiting after one was returned.
    lag: usize,
}

impl<T: Copy> Pictures<T> {
    fn new(most_held: usize) -> Self {
        Self {
            most_held,
            unsent: 0,
            sent: 0,
            old: 0,
            silence: 0,
            is_paused: false,
            origins: VecDeque::new(),
            lag: most_held,
        }
    }

    fn add(&mut self, origin: T) {
        self.origins.push_back(origin);
        if self.origins.len() > self.most_held + 1 {
            self.origins.pop_front();
        }
        self.unsent += 1;
        self.silence += 1;
    }

    /// Counts the added pictures as taken by the decoder.
    fn send(&mut self) {
        self.sent += self.unsent;
        self.unsent = 0;
    }

    /// Counts a returned picture. Returns its origin if it belongs to this pass.
    fn returned(&mut self) -> Option<T> {
        self.silence = 0;
        self.is_paused = false;
        self.sent = self.sent.saturating_sub(1);
        let is_old = self.old > 0;
        self.old = self.old.saturating_sub(1);
        if is_old {
            return None;
        }
        self.lag = self.lag.min(self.waiting());
        let newest = self.origins.len().checked_sub(1)?;
        Some(self.origins[newest.saturating_sub(self.lag)])
    }

    fn drop_unsent(&mut self) {
        let sent = self.origins.len().saturating_sub(self.unsent);
        self.origins.truncate(sent);
        self.unsent = 0;
    }

    fn waiting(&self) -> usize {
        self.unsent + self.sent
    }

    /// Pictures added since one was returned or a pause started.
    fn silence(&self) -> usize {
        self.silence
    }

    /// Whether nothing was returned for more pictures than the decoder holds.
    fn is_silent(&self) -> bool {
        self.silence > self.most_held
    }

    /// Whether nothing was returned since a pause started.
    fn is_paused(&self) -> bool {
        self.is_paused
    }

    /// Starts a pause, and drops the pictures that were not sent. Returns
    /// false when nothing was returned since the last one.
    fn pause(&mut self) -> bool {
        self.drop_unsent();
        self.silence = 0;
        !std::mem::replace(&mut self.is_paused, true)
    }

    fn too_many(&self) -> bool {
        self.waiting() > self.most_held
    }

    fn start_pass(&mut self) {
        self.origins.clear();
        self.unsent = 0;
        self.silence = 0;
        self.is_paused = false;
        self.old = self.sent;
    }
}

const NAL_SLICE: u8 = 1;
const NAL_IDR_SLICE: u8 = 5;
const NAL_SEQUENCE_PARAMETER_SET: u8 = 7;

/// Type of each NAL unit in Annex B `data`.
fn nal_units(data: &[u8]) -> impl Iterator<Item = u8> + '_ {
    data.windows(4)
        .filter(|w| w.starts_with(&[0, 0, 1]))
        .map(|w| w[3] & 0x1f)
}

/// Whether Annex B `data` holds a sequence parameter set or an IDR slice.
fn starts_decoding(data: &[u8]) -> bool {
    nal_units(data).any(|kind| matches!(kind, NAL_IDR_SLICE | NAL_SEQUENCE_PARAMETER_SET))
}

/// Whether Annex B `data` holds a slice of a picture.
fn has_picture(data: &[u8]) -> bool {
    nal_units(data).any(|kind| matches!(kind, NAL_SLICE | NAL_IDR_SLICE))
}

/// Hal-backed JPEG stream: decodes JPEGs directly into a ring of NV12
/// dma-buf tensors so the published fd is the same one the codec wrote into.
pub struct JpegStream {
    processor: ImageProcessor,
    decoder: ImageDecoder,
    dst_ring: Vec<TensorDyn>,
    next_dst: usize,
}

impl JpegStream {
    pub fn new() -> Result<Self, Box<dyn Error>> {
        Ok(Self {
            processor: ImageProcessor::new()?,
            decoder: ImageDecoder::new(),
            dst_ring: Vec::new(),
            next_dst: 0,
        })
    }

    /// Decode one JPEG message into the next NV12 dma-buf tensor slot and
    /// return a reference to it.
    pub fn decode(&mut self, data: &[u8]) -> Result<&TensorDyn, Box<dyn Error>> {
        let opts = DecodeOptions::default().with_format(PixelFormat::Nv12);

        if self.dst_ring.is_empty() {
            let info = peek_info(data, &opts)?;
            info!(
                "JPEG dimensions are: {}x{} (decoding to NV12)",
                info.width, info.height
            );
            for _ in 0..JPEG_RING_DEPTH {
                let t = self.processor.create_image(
                    info.width,
                    info.height,
                    PixelFormat::Nv12,
                    DType::U8,
                    None,
                )?;
                self.dst_ring.push(t);
            }
        }

        let idx = self.next_dst;
        self.next_dst = (self.next_dst + 1) % self.dst_ring.len();
        self.dst_ring[idx].load_image(&mut self.decoder, data, &opts)?;
        Ok(&self.dst_ring[idx])
    }
}

#[cfg(test)]
mod tests {
    use super::{has_picture, starts_decoding, Pictures, Time};

    fn at(sec: i32) -> Time {
        Time { sec, nanosec: 0 }
    }

    #[test]
    fn decoding_starts_at_a_parameter_set_or_an_idr_slice() {
        for (data, expected) in [
            (&[0, 0, 0, 1, 0x67, 1][..], true),
            (&[0, 0, 1, 0x65], true),
            (&[0, 0, 0, 1, 0x09, 0x10, 0, 0, 0, 1, 0x27, 1], true),
            (&[0, 0, 0, 1, 0x41, 1], false),
            (&[0, 0, 0, 1, 0x68, 1, 0, 0, 1, 0x06, 1], false),
            (&[0x67, 0x65, 0, 0, 1], false),
            (&[], false),
            (&[0, 0, 0, 2, 0x67, 1, 0, 0, 0, 2, 0x65, 0x80], false),
        ] {
            assert_eq!(starts_decoding(data), expected, "{data:?}");
        }
    }

    #[test]
    fn a_message_with_a_slice_has_a_picture() {
        for (data, expected) in [
            (&[0, 0, 0, 1, 0x67, 1, 0, 0, 1, 0x65, 0x88][..], true),
            (&[0, 0, 1, 0x41, 0x9a, 0, 0, 1, 0x41, 0x9a], true),
            (&[0, 0, 1, 0x67, 0x80, 0, 0, 1, 0x68, 0x80], false),
            (&[], false),
        ] {
            assert_eq!(has_picture(data), expected, "{data:?}");
        }
    }

    #[test]
    fn pictures_of_an_earlier_pass_are_recognised() {
        let mut pictures = Pictures::new(4);
        for i in 0..4 {
            pictures.add(at(i));
            pictures.send();
        }
        assert_eq!(pictures.returned(), Some(at(0)));
        pictures.add(at(4));
        assert!(!pictures.too_many());
        pictures.start_pass();
        for i in 5..7 {
            pictures.add(at(i));
            pictures.send();
        }
        assert!(pictures.too_many());
        let current: Vec<_> = (0..5).map(|_| pictures.returned()).collect();
        assert_eq!(current, [None, None, None, Some(at(5)), Some(at(6))]);
        assert_eq!(pictures.waiting(), 0);
    }

    #[test]
    fn a_picture_returned_before_data_is_taken_has_its_own_stamp() {
        let mut pictures = Pictures::new(12);
        for i in 0..3 {
            pictures.add(at(i));
            pictures.send();
        }
        assert_eq!(pictures.returned(), Some(at(0)));
        pictures.add(at(3));
        assert_eq!(pictures.returned(), Some(at(1)));
        pictures.add(at(4));
        pictures.send();
        assert_eq!(pictures.returned(), Some(at(2)));
    }

    #[test]
    fn stamps_follow_a_decoder_that_holds_fewer_pictures() {
        let mut pictures = Pictures::new(12);
        for i in 0..3 {
            pictures.add(at(i));
            pictures.send();
        }
        let stamps: Vec<_> = (0..3).map(|_| pictures.returned()).collect();
        assert_eq!(stamps, [Some(at(0)), Some(at(1)), Some(at(2))]);
        pictures.add(at(3));
        pictures.send();
        assert_eq!(pictures.returned(), Some(at(3)));
    }

    #[test]
    fn pictures_of_an_earlier_pass_do_not_change_later_stamps() {
        let mut pictures = Pictures::new(12);
        for i in 0..3 {
            pictures.add(at(i));
            pictures.send();
        }
        assert_eq!(pictures.returned(), Some(at(0)));
        pictures.add(at(3));
        assert_eq!(pictures.returned(), Some(at(1)));

        pictures.start_pass();
        pictures.add(at(4));
        pictures.send();
        assert_eq!(pictures.returned(), None);
        assert_eq!(pictures.waiting(), 1);
        pictures.add(at(5));
        pictures.send();
        for i in 6..9 {
            pictures.add(at(i));
            pictures.send();
            assert_eq!(pictures.returned(), Some(at(i - 2)));
        }
    }

    #[test]
    fn stamps_are_kept_for_as_many_pictures_as_the_decoder_holds() {
        let mut pictures = Pictures::new(12);
        for i in 0..13 {
            pictures.add(at(i));
            pictures.send();
        }
        assert_eq!(pictures.returned(), Some(at(0)));
        for i in 13..100 {
            pictures.add(at(i));
            pictures.send();
            assert_eq!(pictures.returned(), Some(at(i - 12)));
        }
        assert_eq!(pictures.origins.len(), 13);
    }

    #[test]
    fn stamps_of_dropped_input_are_not_used() {
        let mut pictures = Pictures::new(12);
        pictures.add(at(0));
        pictures.send();
        pictures.add(at(1));
        assert!(pictures.pause());
        pictures.add(at(2));
        pictures.send();
        assert_eq!(pictures.returned(), Some(at(0)));
        assert_eq!(pictures.returned(), Some(at(2)));
    }
}
