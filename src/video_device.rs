// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Search for the V4L2 device that decodes H.264.
//!
//! Devices are asked for their capabilities, and memory-to-memory devices also
//! for their formats. No buffer or format is changed on any device.

use log::warn;
use nix::{errno::Errno, fcntl::OFlag};
use std::{
    ffi::OsString,
    fs::{self, File, OpenOptions},
    io,
    os::{
        fd::AsRawFd,
        unix::fs::{FileTypeExt, OpenOptionsExt},
    },
    path::{Path, PathBuf},
    thread::sleep,
    time::Duration,
};

const CAP_VIDEO_M2M_MPLANE: u32 = 0x4000;
const CAP_VIDEO_M2M: u32 = 0x8000;
const CAP_DEVICE_CAPS: u32 = 0x8000_0000;

const BUF_TYPE_VIDEO_OUTPUT: u32 = 2;
const BUF_TYPE_VIDEO_OUTPUT_MPLANE: u32 = 10;

const PIX_FMT_H264: u32 = u32::from_le_bytes(*b"H264");

/// Most formats that are read from one device.
const MAX_FORMATS: u32 = 64;

/// Number of times that a device is tried while it is not ready, and the time
/// between them.
const TRIES: usize = 11;
const TRY_INTERVAL: Duration = Duration::from_millis(200);

/// The video devices of a system.
pub trait Devices {
    type Node: Node;

    /// Paths of the devices in the order in which they are tried.
    fn paths(&self) -> Vec<PathBuf>;

    fn open(&self, path: &Path) -> io::Result<Self::Node>;
}

/// An open video device.
pub trait Node {
    /// Capabilities of this device, as `V4L2_CAP_*` flags.
    fn capabilities(&self) -> io::Result<u32>;

    /// Pixel format number `index` of the queue `buf_type`.
    ///
    /// # Errors
    ///
    /// When the queue has no such format.
    fn format(&self, buf_type: u32, index: u32) -> io::Result<u32>;
}

/// How the H.264 decoder is chosen.
#[derive(Debug, PartialEq, Eq)]
pub enum DecoderDevice {
    /// The environment names it.
    Named(OsString),
    /// The device that was found.
    Found(PathBuf),
    /// The environment names the Hantro library instead of a device.
    Hantro,
    /// No V4L2 device decodes H.264.
    Missing,
}

impl DecoderDevice {
    /// Uses the `backend` and the device `named` by the environment. When they
    /// are unset, empty or, for the backend, not `hantro`, searches `devices`.
    pub fn choose(
        backend: Option<OsString>,
        named: Option<OsString>,
        devices: &impl Devices,
    ) -> Self {
        if backend.is_some_and(|b| b.eq_ignore_ascii_case("hantro")) {
            return Self::Hantro;
        }
        if let Some(named) = named.filter(|n| !n.is_empty()) {
            return Self::Named(named);
        }
        search(devices).map_or(Self::Missing, Self::Found)
    }
}

/// Finds the first device that decodes H.264. While there is none, devices that
/// report `ENODEV` are tried again for up to two seconds.
fn search(devices: &impl Devices) -> Option<PathBuf> {
    let mut paths = devices.paths();
    for remaining in (0..TRIES).rev() {
        let mut not_ready = Vec::new();
        for path in paths {
            match decodes_h264(devices, &path) {
                Ok(true) => return Some(path),
                Ok(false) => {}
                Err(e) if remaining > 0 && e.raw_os_error() == Some(Errno::ENODEV as i32) => {
                    not_ready.push(path);
                }
                Err(e) => warn!("Could not query video device {}: {e}", path.display()),
            }
        }
        if not_ready.is_empty() {
            break;
        }
        paths = not_ready;
        sleep(TRY_INTERVAL);
    }
    None
}

fn decodes_h264(devices: &impl Devices, path: &Path) -> io::Result<bool> {
    let node = devices.open(path)?;
    let capabilities = node.capabilities()?;
    let buf_type = if capabilities & CAP_VIDEO_M2M_MPLANE != 0 {
        BUF_TYPE_VIDEO_OUTPUT_MPLANE
    } else if capabilities & CAP_VIDEO_M2M != 0 {
        BUF_TYPE_VIDEO_OUTPUT
    } else {
        return Ok(false);
    };
    Ok((0..MAX_FORMATS)
        .map_while(|index| node.format(buf_type, index).ok())
        .any(|format| format == PIX_FMT_H264))
}

/// The `/dev/video*` devices.
pub struct SystemDevices;

impl Devices for SystemDevices {
    type Node = File;

    fn paths(&self) -> Vec<PathBuf> {
        let mut paths: Vec<(u32, PathBuf)> = fs::read_dir("/dev")
            .into_iter()
            .flatten()
            .flatten()
            .filter(|entry| entry.file_type().is_ok_and(|t| t.is_char_device()))
            .filter_map(|entry| {
                let name = entry.file_name().into_string().ok()?;
                let number = name.strip_prefix("video")?.parse().ok()?;
                Some((number, entry.path()))
            })
            .collect();
        paths.sort();
        paths.into_iter().map(|(_, path)| path).collect()
    }

    fn open(&self, path: &Path) -> io::Result<File> {
        OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(OFlag::O_NONBLOCK.bits())
            .open(path)
    }
}

impl Node for File {
    fn capabilities(&self) -> io::Result<u32> {
        let mut capability = Capability::default();
        // SAFETY: the descriptor is open, and the struct has the layout of
        // `v4l2_capability`.
        unsafe { querycap(self.as_raw_fd(), &mut capability) }?;
        Ok(match capability.capabilities & CAP_DEVICE_CAPS {
            0 => capability.capabilities,
            _ => capability.device_caps,
        })
    }

    fn format(&self, buf_type: u32, index: u32) -> io::Result<u32> {
        let mut description = FormatDescription {
            index,
            buf_type,
            ..Default::default()
        };
        // SAFETY: the descriptor is open, and the struct has the layout of
        // `v4l2_fmtdesc`.
        unsafe { enum_fmt(self.as_raw_fd(), &mut description) }?;
        Ok(description.pixel_format)
    }
}

/// `v4l2_capability`
#[repr(C)]
#[derive(Default)]
struct Capability {
    driver: [u8; 16],
    card: [u8; 32],
    bus_info: [u8; 32],
    version: u32,
    capabilities: u32,
    device_caps: u32,
    reserved: [u32; 3],
}

/// `v4l2_fmtdesc`
#[repr(C)]
#[derive(Default)]
struct FormatDescription {
    index: u32,
    buf_type: u32,
    flags: u32,
    description: [u8; 32],
    pixel_format: u32,
    mbus_code: u32,
    reserved: [u32; 3],
}

const _: () = assert!(size_of::<Capability>() == 104);
const _: () = assert!(size_of::<FormatDescription>() == 64);

nix::ioctl_read!(querycap, b'V', 0, Capability);
nix::ioctl_readwrite!(enum_fmt, b'V', 2, FormatDescription);

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    const CAP_VIDEO_CAPTURE: u32 = 0x1;
    const CAP_STREAMING: u32 = 0x0400_0000;
    const NV12: u32 = u32::from_le_bytes(*b"NV12");
    const HEVC: u32 = u32::from_le_bytes(*b"HEVC");

    /// A device list that fails the test when it is used.
    struct Untouched;

    impl Devices for Untouched {
        type Node = File;

        fn paths(&self) -> Vec<PathBuf> {
            panic!("the video devices were listed");
        }

        fn open(&self, path: &Path) -> io::Result<File> {
            panic!("{} was opened", path.display());
        }
    }

    #[derive(Clone, Copy)]
    enum Fake {
        /// Fails the test when it is asked for formats.
        Capture,
        /// Capabilities, queue and the formats of that queue.
        M2m(u32, u32, &'static [u32]),
        Unusable,
        /// Decodes H.264 once it was opened this many times before.
        Late(usize),
    }

    const DECODER: Fake = Fake::M2m(CAP_VIDEO_M2M, BUF_TYPE_VIDEO_OUTPUT, &[HEVC, PIX_FMT_H264]);
    const DECODER_MPLANE: Fake = Fake::M2m(
        CAP_VIDEO_M2M_MPLANE,
        BUF_TYPE_VIDEO_OUTPUT_MPLANE,
        &[HEVC, PIX_FMT_H264],
    );
    const ENCODER: Fake = Fake::M2m(CAP_VIDEO_M2M, BUF_TYPE_VIDEO_OUTPUT, &[NV12]);

    struct FakeDevices<'a> {
        nodes: &'a [Fake],
        opened: RefCell<Vec<PathBuf>>,
    }

    impl Devices for FakeDevices<'_> {
        type Node = Fake;

        fn paths(&self) -> Vec<PathBuf> {
            (0..self.nodes.len()).map(path).collect()
        }

        fn open(&self, path: &Path) -> io::Result<Fake> {
            let index = self.paths().iter().position(|p| p == path).unwrap();
            self.opened.borrow_mut().push(path.into());
            let opened = self.opened.borrow().iter().filter(|p| *p == path).count();
            match self.nodes[index] {
                Fake::Late(before) if opened <= before => Err(Errno::ENODEV.into()),
                Fake::Late(_) => Ok(DECODER),
                Fake::Unusable => Err(io::ErrorKind::PermissionDenied.into()),
                node => Ok(node),
            }
        }
    }

    impl Node for Fake {
        fn capabilities(&self) -> io::Result<u32> {
            Ok(CAP_STREAMING
                | match self {
                    Fake::M2m(capabilities, ..) => *capabilities,
                    _ => CAP_VIDEO_CAPTURE,
                })
        }

        fn format(&self, buf_type: u32, index: u32) -> io::Result<u32> {
            let Fake::M2m(_, queue, formats) = self else {
                panic!("a capture device was asked for its formats");
            };
            assert_eq!(buf_type, *queue);
            let format = formats.get(index as usize).copied();
            format.ok_or(io::ErrorKind::InvalidInput.into())
        }
    }

    fn path(index: usize) -> PathBuf {
        format!("/dev/video{index}").into()
    }

    fn search(nodes: &[Fake]) -> (DecoderDevice, usize) {
        let devices = FakeDevices {
            nodes,
            opened: RefCell::default(),
        };
        let device = DecoderDevice::choose(None, None, &devices);
        (device, devices.opened.take().len())
    }

    #[test]
    fn the_decoder_is_found_in_both_memory_to_memory_forms() {
        for decoder in [DECODER, DECODER_MPLANE] {
            let nodes = [Fake::Capture, Fake::Unusable, ENCODER, decoder];
            assert_eq!(search(&nodes), (DecoderDevice::Found(path(3)), 4));
        }
    }

    #[test]
    fn the_search_ends_at_the_first_decoder() {
        let nodes = [DECODER, DECODER_MPLANE, Fake::Capture];
        assert_eq!(search(&nodes), (DecoderDevice::Found(path(0)), 1));
    }

    #[test]
    fn a_system_without_a_decoder_has_none() {
        assert_eq!(search(&[]), (DecoderDevice::Missing, 0));
        let nodes = [Fake::Capture, ENCODER, Fake::Unusable];
        assert_eq!(search(&nodes), (DecoderDevice::Missing, 3));
    }

    #[test]
    fn a_device_that_is_not_ready_is_tried_again() {
        let nodes = [Fake::Capture, Fake::Late(2)];
        assert_eq!(search(&nodes), (DecoderDevice::Found(path(1)), 4));
        let nodes = [Fake::Late(usize::MAX), Fake::Capture, Fake::Unusable];
        assert_eq!(search(&nodes), (DecoderDevice::Missing, TRIES + 2));
    }

    #[test]
    fn a_named_device_is_used_without_a_search() {
        let device = DecoderDevice::choose(None, Some("/dev/video9".into()), &Untouched);
        assert_eq!(device, DecoderDevice::Named("/dev/video9".into()));
        let device = DecoderDevice::choose(Some("Hantro".into()), None, &Untouched);
        assert_eq!(device, DecoderDevice::Hantro);
    }

    #[test]
    fn an_empty_name_is_not_a_device() {
        let devices = FakeDevices {
            nodes: &[DECODER],
            opened: RefCell::default(),
        };
        let device = DecoderDevice::choose(None, Some("".into()), &devices);
        assert_eq!(device, DecoderDevice::Found(path(0)));
    }
}
