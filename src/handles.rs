// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! File descriptors under which decoded pictures are published.

use nix::{fcntl::OFlag, unistd::dup3};
use std::{
    collections::VecDeque,
    io,
    os::fd::{AsRawFd, BorrowedFd, OwnedFd, RawFd},
};

/// Descriptors that refer to the buffers of the last pictures.
#[derive(Default)]
pub struct Handles {
    /// The one used longest ago comes first.
    fds: VecDeque<OwnedFd>,
}

impl Handles {
    /// Makes the next of `count` descriptors refer to `buffer` and returns it.
    /// It refers to that buffer until `count` more calls. With a smaller
    /// `count` than before, the ones used longest ago are closed.
    ///
    /// # Errors
    ///
    /// When the descriptor cannot be duplicated.
    pub fn assign(&mut self, buffer: BorrowedFd, count: usize) -> io::Result<RawFd> {
        let count = count.max(1);
        while self.fds.len() > count {
            self.fds.pop_front();
        }
        let is_full = self.fds.len() == count;
        let fd = match self.fds.pop_front_if(|_| is_full) {
            Some(mut fd) => {
                dup3(buffer, &mut fd, OFlag::O_CLOEXEC)?;
                fd
            }
            None => buffer.try_clone_to_owned()?,
        };
        let handle = fd.as_raw_fd();
        self.fds.push_back(fd);
        Ok(handle)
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
        for count in [4, 2] {
            let mut assigned = Vec::new();
            for file in files.iter().cycle().take(20) {
                let handle = handles.assign(file.as_fd(), count).unwrap();
                assigned.push((handle, inode(file.as_fd())));
                for (handle, expected) in assigned.iter().rev().take(count) {
                    // SAFETY: `handles` keeps the descriptor open.
                    let handle = unsafe { BorrowedFd::borrow_raw(*handle) };
                    assert_eq!(inode(handle), *expected);
                }
            }
            let mut used: Vec<_> = assigned.iter().map(|(handle, _)| handle).collect();
            used.sort_unstable();
            used.dedup();
            assert_eq!(used.len(), count);
        }
    }
}
