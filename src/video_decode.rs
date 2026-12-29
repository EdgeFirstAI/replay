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
use std::{error::Error, thread::sleep, time::Duration};
use videostream::decoder::{CodecBackend, DecodeReturnCode, Decoder, DecoderCodec};
use videostream::encoder::VSLRect;
use videostream::frame::Frame;

const JPEG_RING_DEPTH: usize = 4;

pub struct VideoDecoder {
    decoder: Decoder,
    last_data: Vec<u8>,
    needs_key_frame: bool,
    visible_logged: bool,
    pub frame_count: usize,
}

impl VideoDecoder {
    /// Opens the H.264 decoder of `backend`.
    pub fn new(backend: CodecBackend) -> Result<Self, Box<dyn Error>> {
        Ok(VideoDecoder {
            decoder: Decoder::create_ex(DecoderCodec::H264, 30, backend)?,
            last_data: Vec::new(),
            needs_key_frame: true,
            visible_logged: false,
            frame_count: 0,
        })
    }

    /// Drops input that was not decoded, and ignores messages until the next
    /// one with a key frame.
    pub fn start_pass(&mut self) {
        self.last_data.clear();
        self.needs_key_frame = true;
    }

    /// Visible (post-crop) frame rectangle as reported by the H264 decoder.
    /// Only valid after the first frame has decoded.
    pub fn crop(&self) -> Result<VSLRect, Box<dyn Error>> {
        Ok(self.decoder.crop()?)
    }

    /// Decode one H264 message and return the next NV12 frame, if any. There is
    /// none before the first key frame of a pass.
    ///
    /// The returned `Frame` borrows a slot from the VPU pool — keep it alive
    /// across the publish call(s) so the receiver can still open its fd.
    ///
    /// `decode_frame` is transiently fallible: the V4L2 m2m OUTPUT queue
    /// can be momentarily full and the backend returns an `Io("Decoder Error")`
    /// until a slot frees up. We retry the same data on error, sleeping
    /// briefly between attempts, matching the camera-service replay pattern.
    pub fn decode_h264_msg(&mut self, data: &[u8]) -> Result<Option<Frame>, Box<dyn Error>> {
        const MAX_RETRIES: usize = 20;
        const RETRY_SLEEP: Duration = Duration::from_millis(5);

        if self.needs_key_frame && !starts_decoding(data) {
            return Ok(None);
        }
        self.needs_key_frame = false;
        self.last_data.extend_from_slice(data);
        let mut consumed = 0;
        let mut retries = 0;

        while consumed < self.last_data.len() {
            let slice = &self.last_data[consumed..];
            match self.decoder.decode_frame(slice) {
                Ok((ret, used, frame)) => {
                    consumed += used;
                    retries = 0;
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
                    if retries > MAX_RETRIES {
                        warn!("Persistent decoder error after {retries} retries: {e:?}");
                        self.last_data.drain(..consumed);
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

/// Whether Annex B `data` holds a sequence parameter set or an IDR slice.
fn starts_decoding(data: &[u8]) -> bool {
    const IDR_SLICE: u8 = 5;
    const SEQUENCE_PARAMETER_SET: u8 = 7;
    data.windows(4)
        .filter(|w| w.starts_with(&[0, 0, 1]))
        .any(|w| matches!(w[3] & 0x1f, IDR_SLICE | SEQUENCE_PARAMETER_SET))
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
    use super::starts_decoding;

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
        ] {
            assert_eq!(starts_decoding(data), expected, "{data:?}");
        }
    }
}
