// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! File descriptors under which decoded pictures are published.

use nix::{fcntl::OFlag, unistd::dup3};
use std::{
    io,
    os::fd::{AsRawFd, BorrowedFd, OwnedFd, RawFd},
};

/// Number of descriptors that are used in turn.
pub const HANDLES: usize = 4;

/// Descriptors that refer to the buffers of the last [`HANDLES`] pictures.
#[derive(Default)]
pub struct Handles {
    fds: Vec<OwnedFd>,
    next: usize,
}

impl Handles {
    /// Makes the next descriptor refer to `buffer` and returns it. It refers
    /// to that buffer until [`HANDLES`] more calls.
    ///
    /// # Errors
    ///
    /// When the descriptor cannot be duplicated.
    pub fn assign(&mut self, buffer: BorrowedFd) -> io::Result<RawFd> {
        if self.fds.len() < HANDLES {
            let fd = buffer.try_clone_to_owned()?;
            let handle = fd.as_raw_fd();
            self.fds.push(fd);
            return Ok(handle);
        }
        let fd = &mut self.fds[self.next];
        dup3(buffer, fd, OFlag::O_CLOEXEC)?;
        self.next = (self.next + 1) % HANDLES;
        Ok(fd.as_raw_fd())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nix::sys::stat::fstat;
    use std::{fs::File, os::fd::AsFd};

    fn inode(fd: BorrowedFd) -> u64 {
        fstat(fd).unwrap().st_ino
    }

    #[test]
    fn a_descriptor_refers_to_its_buffer_until_it_is_used_again() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/src");
        let files = ["args.rs", "main.rs", "output.rs", "topics.rs", "restamp.rs"];
        let files = files.map(|name| File::open(format!("{dir}/{name}")).unwrap());
        let mut handles = Handles::default();
        let mut assigned = Vec::new();
        for file in files.iter().cycle().take(20) {
            assigned.push((handles.assign(file.as_fd()).unwrap(), inode(file.as_fd())));
            for (handle, expected) in assigned.iter().rev().take(HANDLES) {
                // SAFETY: `handles` keeps the descriptor open.
                let handle = unsafe { BorrowedFd::borrow_raw(*handle) };
                assert_eq!(inode(handle), *expected);
            }
        }
        let mut used: Vec<_> = assigned.iter().map(|(handle, _)| handle).collect();
        used.sort_unstable();
        used.dedup();
        assert_eq!(used.len(), HANDLES);
    }
}
