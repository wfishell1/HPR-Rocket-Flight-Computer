//! Fake SD card.
//!
//! The flight log code (`flight::sd_log`) writes through the `drivers::sd::Storage` trait, so
//! the SD card needs no register-level fake: the in-memory card that ships with that trait
//! (`drivers::sd::mem`) behaves like a card behind a file system. Written bytes only become
//! visible ("durable") after `flush`/`close`, so a test can check what survives a power loss.
//!
//! Re-exported here so every fake lives in one place.

pub use drivers::sd::mem::{MemFile as FakeSdFile, MemStorage as FakeSdCard};
