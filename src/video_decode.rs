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
use log::{info, trace, warn};
use std::{
    error::Error,
    thread::sleep,
    time::{Duration, Instant},
};
use videostream::decoder::{CodecBackend, DecodeReturnCode, Decoder, DecoderCodec};
use videostream::encoder::VSLRect;
use videostream::frame::Frame;

const JPEG_RING_DEPTH: usize = 4;

pub struct VideoDecoder {
    decoder: Decoder,
    last_data: Vec<u8>,
    /// Messages ignored in this pass while waiting for a key frame.
    ignored: usize,
    needs_key_frame: bool,
    has_failed: bool,
    pictures: Pictures,
    visible_logged: bool,
    pub frame_count: usize,
}

impl VideoDecoder {
    /// Opens the H.264 decoder of `backend`.
    pub fn new(backend: CodecBackend) -> Result<Self, Box<dyn Error>> {
        Ok(VideoDecoder {
            decoder: Decoder::create_ex(DecoderCodec::H264, 30, backend)?,
            last_data: Vec::new(),
            ignored: 0,
            needs_key_frame: true,
            has_failed: false,
            pictures: Pictures::default(),
            visible_logged: false,
            frame_count: 0,
        })
    }

    /// Drops input that was not decoded and pictures that were not returned,
    /// and ignores messages until the next one with a key frame.
    pub fn start_pass(&mut self) {
        self.pictures.start_pass(count_pictures(&self.last_data));
        self.last_data.clear();
        self.ignored = 0;
        self.needs_key_frame = true;
    }

    /// Logs a warning when the messages of this pass had no key frame.
    pub fn end_pass(&self) {
        if self.needs_key_frame && self.ignored > 0 {
            warn!(
                "No key frame in {} H.264 messages, which are published without pictures. \
                 Decoding needs an Annex B stream with an IDR frame or a sequence parameter set",
                self.ignored
            );
        }
    }

    /// Whether the decoder has failed. It decodes nothing from then on.
    pub fn has_failed(&self) -> bool {
        self.has_failed
    }

    /// Visible (post-crop) frame rectangle as reported by the H264 decoder.
    /// Only valid after the first frame has decoded.
    pub fn crop(&self) -> Result<VSLRect, Box<dyn Error>> {
        Ok(self.decoder.crop()?)
    }

    /// Decode one H264 message and return the next NV12 frame, if any. There is
    /// none before the first key frame of a pass, or after a failure.
    ///
    /// The returned `Frame` borrows a slot from the VPU pool — keep it alive
    /// across the publish call(s) so the receiver can still open its fd.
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
    pub fn decode_h264_msg(&mut self, data: &[u8]) -> Result<Option<Frame>, Box<dyn Error>> {
        const MAX_RETRIES: usize = 20;
        const MAX_RETRY_TIME: Duration = Duration::from_secs(1);
        const RETRY_SLEEP: Duration = Duration::from_millis(5);

        if self.has_failed {
            return Ok(None);
        }
        if self.needs_key_frame && !starts_decoding(data) {
            self.ignored += 1;
            return Ok(None);
        }
        self.needs_key_frame = false;
        self.pictures.sent(count_pictures(data));
        self.last_data.extend_from_slice(data);
        let mut consumed = 0;
        let mut retries = 0;
        let mut progress = Instant::now();

        while consumed < self.last_data.len() {
            let slice = &self.last_data[consumed..];
            match self.decoder.decode_frame(slice) {
                Ok((ret, used, frame)) => {
                    consumed += used;
                    retries = 0;
                    progress = Instant::now();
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
                        if !self.pictures.returned() {
                            continue;
                        }
                        self.last_data.drain(..consumed);
                        return Ok(Some(f));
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
                    sleep(RETRY_SLEEP);
                }
            }
        }

        self.last_data.drain(..consumed);
        Ok(None)
    }
}

/// Pictures that were sent to the decoder and not returned by it.
#[derive(Default)]
struct Pictures {
    waiting: usize,
    /// How many of the next pictures belong to an earlier pass.
    old: usize,
}

impl Pictures {
    /// Most pictures of an earlier pass that are dropped.
    const MAX_OLD: usize = 20;

    fn sent(&mut self, count: usize) {
        self.waiting += count;
    }

    /// Counts a returned picture. Returns whether it belongs to this pass.
    fn returned(&mut self) -> bool {
        self.waiting = self.waiting.saturating_sub(1);
        let is_old = self.old > 0;
        self.old = self.old.saturating_sub(1);
        !is_old
    }

    /// Starts a pass, when `dropped` pictures did not reach the decoder.
    fn start_pass(&mut self, dropped: usize) {
        self.waiting = self.waiting.saturating_sub(dropped).min(Self::MAX_OLD);
        self.old = self.waiting;
    }
}

const NAL_SLICE: u8 = 1;
const NAL_IDR_SLICE: u8 = 5;
const NAL_SEQUENCE_PARAMETER_SET: u8 = 7;

/// Type and first payload byte of each NAL unit in Annex B `data`.
fn nal_units(data: &[u8]) -> impl Iterator<Item = (u8, Option<u8>)> + '_ {
    data.windows(4)
        .enumerate()
        .filter(|(_, w)| w.starts_with(&[0, 0, 1]))
        .map(|(at, w)| (w[3] & 0x1f, data.get(at + 4).copied()))
}

/// Whether Annex B `data` holds a sequence parameter set or an IDR slice.
fn starts_decoding(data: &[u8]) -> bool {
    nal_units(data).any(|(kind, _)| matches!(kind, NAL_IDR_SLICE | NAL_SEQUENCE_PARAMETER_SET))
}

/// Number of pictures that start in Annex B `data`.
fn count_pictures(data: &[u8]) -> usize {
    // The first bit of a slice is set when the slice starts at macroblock 0.
    nal_units(data)
        .filter(|(kind, _)| matches!(*kind, NAL_SLICE | NAL_IDR_SLICE))
        .filter(|(_, first)| first.is_some_and(|b| b & 0x80 != 0))
        .count()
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
    use super::{count_pictures, starts_decoding, Pictures};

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
    fn pictures_are_counted_by_their_first_slice() {
        for (data, expected) in [
            (&[0, 0, 0, 1, 0x67, 1, 0, 0, 1, 0x65, 0x88][..], 1),
            (&[0, 0, 1, 0x41, 0x9a, 0, 0, 1, 0x41, 0x02], 1),
            (&[0, 0, 1, 0x41, 0x9a, 0, 0, 1, 0x41, 0x9a], 2),
            (&[0, 0, 1, 0x67, 0x80, 0, 0, 1, 0x68, 0x80], 0),
            (&[0, 0, 1, 0x65], 0),
        ] {
            assert_eq!(count_pictures(data), expected, "{data:?}");
        }
    }

    #[test]
    fn pictures_of_an_earlier_pass_are_recognised() {
        let mut pictures = Pictures::default();
        pictures.sent(5);
        assert!(pictures.returned());
        pictures.start_pass(1);
        pictures.sent(4);
        let current: Vec<_> = (0..5).map(|_| pictures.returned()).collect();
        assert_eq!(current, [false, false, false, true, true]);
    }

    #[test]
    fn pictures_that_the_decoder_lost_delay_a_pass_by_a_limited_number() {
        let mut pictures = Pictures::default();
        pictures.sent(1000);
        pictures.start_pass(0);
        pictures.sent(100);
        let dropped = (0..100).filter(|_| !pictures.returned()).count();
        assert_eq!(dropped, Pictures::MAX_OLD);
    }
}
