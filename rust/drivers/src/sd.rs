//! Storage interface for the SD card.
//!
//! Replaces the SdFat calls made by `Main Code/SD.ino` (`SD.exists`, `SD.open`,
//! `SD.remove`, `FsFile::write/read/flush/close`) with two traits, so the logging
//! code in `flight::sd_log` doesn't depend on a particular card driver.
//!
//! Not here yet: the hardware backend. `beginSD()` / `restartSD()` (SD.ino:57-94)
//! start the Teensy's built-in SDIO port; a real `Storage` impl will do that in its
//! constructor and return `Err` on failure instead of only printing (SD.ino issue L8).
//!
//! `mem::MemStorage` (feature `std`) is an in-memory card for tests. Like a real card,
//! written bytes only become durable on `flush`/`close`, so tests can check what
//! survives a power loss.

/// Errors a storage backend can report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SdError {
    /// `open_read` / `remove` on a file that doesn't exist
    NotFound,
    /// the card or file system rejected the operation
    Io,
    /// the card is full
    Full,
}

/// A file system on the card (SdFat `SdFs`).
pub trait Storage {
    type File: StorageFile;

    /// SD.exists(name)
    fn exists(&mut self, name: &str) -> Result<bool, SdError>;

    /// SD.open(name, FILE_WRITE): create the file if missing, writes go to the end.
    fn open_append(&mut self, name: &str) -> Result<Self::File, SdError>;

    /// SD.open(name, FILE_READ)
    fn open_read(&mut self, name: &str) -> Result<Self::File, SdError>;

    /// SD.remove(name)
    fn remove(&mut self, name: &str) -> Result<(), SdError>;
}

/// An open file (SdFat `FsFile`).
pub trait StorageFile {
    /// Append bytes. They may sit in a buffer until `flush`.
    fn write(&mut self, bytes: &[u8]) -> Result<(), SdError>;

    /// Read up to `buf.len()` bytes; `Ok(0)` at end of file.
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, SdError>;

    /// Make everything written so far durable (SdFat `flush`, SD.ino `syncSD`).
    fn flush(&mut self) -> Result<(), SdError>;

    /// Flush and close.
    fn close(self) -> Result<(), SdError>;
}

#[cfg(feature = "std")]
pub mod mem {
    //! In-memory card for tests.
    extern crate std;
    use super::{SdError, Storage, StorageFile};
    use std::cell::RefCell;
    use std::collections::BTreeMap;
    use std::rc::Rc;
    use std::string::{String, ToString};
    use std::vec::Vec;

    #[derive(Default)]
    struct Card {
        /// bytes that reached the card (flushed or closed)
        durable: BTreeMap<String, Vec<u8>>,
    }

    /// Cloning shares the same card, so a test can keep a handle and inspect it.
    #[derive(Clone, Default)]
    pub struct MemStorage {
        card: Rc<RefCell<Card>>,
    }

    impl MemStorage {
        pub fn new() -> Self {
            Self::default()
        }

        /// Put a file on the card (e.g. Settings.txt, or files from earlier flights).
        pub fn insert(&self, name: &str, contents: &[u8]) {
            self.card.borrow_mut().durable.insert(name.to_string(), contents.to_vec());
        }

        /// What a card reader would see: only flushed or closed data.
        pub fn contents(&self, name: &str) -> Option<Vec<u8>> {
            self.card.borrow().durable.get(name).cloned()
        }

        pub fn names(&self) -> Vec<String> {
            self.card.borrow().durable.keys().cloned().collect()
        }
    }

    /// Dropping a `MemFile` without `flush`/`close` loses its pending bytes,
    /// like pulling power on a real card.
    pub struct MemFile {
        card: Rc<RefCell<Card>>,
        name: String,
        pending: Vec<u8>,
        read_pos: usize,
    }

    impl Storage for MemStorage {
        type File = MemFile;

        fn exists(&mut self, name: &str) -> Result<bool, SdError> {
            Ok(self.card.borrow().durable.contains_key(name))
        }

        fn open_append(&mut self, name: &str) -> Result<MemFile, SdError> {
            self.card.borrow_mut().durable.entry(name.to_string()).or_default();
            Ok(MemFile { card: self.card.clone(), name: name.to_string(), pending: Vec::new(), read_pos: 0 })
        }

        fn open_read(&mut self, name: &str) -> Result<MemFile, SdError> {
            if !self.card.borrow().durable.contains_key(name) {
                return Err(SdError::NotFound);
            }
            Ok(MemFile { card: self.card.clone(), name: name.to_string(), pending: Vec::new(), read_pos: 0 })
        }

        fn remove(&mut self, name: &str) -> Result<(), SdError> {
            self.card.borrow_mut().durable.remove(name).map(|_| ()).ok_or(SdError::NotFound)
        }
    }

    impl StorageFile for MemFile {
        fn write(&mut self, bytes: &[u8]) -> Result<(), SdError> {
            self.pending.extend_from_slice(bytes);
            Ok(())
        }

        fn read(&mut self, buf: &mut [u8]) -> Result<usize, SdError> {
            let card = self.card.borrow();
            let data = card.durable.get(&self.name).ok_or(SdError::NotFound)?;
            let n = buf.len().min(data.len().saturating_sub(self.read_pos));
            buf[..n].copy_from_slice(&data[self.read_pos..self.read_pos + n]);
            self.read_pos += n;
            Ok(n)
        }

        fn flush(&mut self) -> Result<(), SdError> {
            let mut card = self.card.borrow_mut();
            card.durable.entry(self.name.clone()).or_default().extend_from_slice(&self.pending);
            self.pending.clear();
            Ok(())
        }

        fn close(mut self) -> Result<(), SdError> {
            self.flush()
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn unflushed_bytes_are_lost_on_power_loss() {
            let card = MemStorage::new();
            let mut s = card.clone();
            let mut f = s.open_append("A.txt").unwrap();
            f.write(b"kept").unwrap();
            f.flush().unwrap();
            f.write(b" lost").unwrap();
            drop(f); // power loss: no flush/close
            assert_eq!(card.contents("A.txt").unwrap(), b"kept");
        }

        #[test]
        fn append_and_read_back() {
            let mut s = MemStorage::new();
            s.insert("B.txt", b"ab");
            let mut f = s.open_append("B.txt").unwrap();
            f.write(b"cd").unwrap();
            f.close().unwrap();
            let mut r = s.open_read("B.txt").unwrap();
            let mut buf = [0u8; 8];
            assert_eq!(r.read(&mut buf).unwrap(), 4);
            assert_eq!(&buf[..4], b"abcd");
            assert_eq!(r.read(&mut buf).unwrap(), 0);
            assert_eq!(s.open_read("missing").err(), Some(SdError::NotFound));
        }
    }
}
