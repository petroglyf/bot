//! Ledger entries: one fixed-size value backed by a **front** and a **back** buffer.
//!
//! Readers only ever pin the front buffer and the single writer only ever fills the
//! back buffer. A commit marks the back as *pending*; the buffers swap as soon as no
//! reader is pinning the front (immediately if nobody is reading, otherwise performed
//! by the last reader to unpin). This gives:
//!
//! - readers a stable `&T` for their whole function call, with no copying or retries,
//! - a writer that never blocks,
//! - "latest wins": several commits while the front is pinned merge into the newest.
//!
//! # Caveat
//!
//! If readers overlap continuously so the front never reaches zero readers, a pending
//! commit stays unpublished until the first gap. Readers are expected to be short (one
//! function call). [`Entry::deferred_commits`] counts how often a commit had to wait.

use std::cell::UnsafeCell;
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use zerocopy::FromZeros;

/// An entry's single writer is already claimed (see [`Entry::writer`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("this ledger entry already has a writer")]
pub struct WriterBusy;

/// A type that can be stored in the ledger.
///
/// Implemented automatically for every `Copy` type that derives zerocopy's `FromZeros`
/// (all-zero bytes are a valid value). That rules out heap data (`Vec`, `String`,
/// `Box`) and references, so every schema is fixed-size plain data: its size is known
/// at compile time, and an entry can start as all-zero memory (see [`Entry::zeroed`]).
pub trait Schema: FromZeros + Copy + Send + Sync + 'static {}

impl<T> Schema for T where T: FromZeros + Copy + Send + Sync + 'static {}

// ── State word layout ───────────────────────────────────────────────────────
//
//   bit 0       front buffer index (0 or 1)
//   bit 1       pending: a committed back buffer is waiting to be published
//   bit 2       writing: the writer is filling the back buffer (blocks swaps)
//   bits 32..64 number of readers pinning the front buffer

const FRONT: u64 = 1;
const PENDING: u64 = 1 << 1;
const WRITING: u64 = 1 << 2;
const ONE_READER: u64 = 1 << 32;

fn reader_count(state: u64) -> u64 {
    state >> 32
}

fn front_index(state: u64) -> usize {
    usize::from(state & FRONT == FRONT)
}

/// Publish the back buffer if that is allowed in `state`, returning the new state.
fn swap_if_ready(state: u64) -> u64 {
    let ready = reader_count(state) == 0 && state & PENDING != 0 && state & WRITING == 0;
    if ready {
        (state ^ FRONT) & !PENDING
    } else {
        state
    }
}

/// Shared bookkeeping for one entry: the swap state machine and the writer claim.
///
/// Every field starts at zero, so a fresh entry is all-zero bytes and the ledger
/// `static` costs no space in the executable however large it is.
pub(crate) struct EntryHeader {
    state: AtomicU64,
    writer_claimed: AtomicU32,
    deferred_commits: AtomicU64,
}

impl EntryHeader {
    const fn new() -> Self {
        Self {
            state: AtomicU64::new(0),
            writer_claimed: AtomicU32::new(0),
            deferred_commits: AtomicU64::new(0),
        }
    }

    /// Atomically apply `f` to the state word, returning `(old, new)`.
    fn update(&self, f: impl Fn(u64) -> u64) -> (u64, u64) {
        let old = self
            .state
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |s| Some(f(s)))
            .unwrap_or_else(|s| s); // closure always returns Some, so this never fails
        (old, f(old))
    }

    /// Pin the front buffer; returns its slot index.
    pub(crate) fn pin(&self) -> usize {
        let (old, _) = self.update(|s| s + ONE_READER);
        front_index(old)
    }

    /// Release one pin, publishing a pending commit if this was the last reader.
    pub(crate) fn unpin(&self) {
        let (old, _) = self.update(|s| swap_if_ready(s - ONE_READER));
        debug_assert!(reader_count(old) > 0, "unpin without a matching pin");
    }

    /// Start writing; returns the back buffer's slot index.
    ///
    /// Clearing `pending` means an unpublished commit is simply overwritten
    /// (latest wins). Setting `writing` prevents a swap while the back is being filled,
    /// so the back buffer stays put until [`Self::commit`].
    pub(crate) fn begin_write(&self) -> usize {
        let (old, _) = self.update(|s| (s | WRITING) & !PENDING);
        debug_assert!(
            old & WRITING == 0,
            "begin_write called twice without commit"
        );
        1 - front_index(old)
    }

    /// Finish writing: mark the back as pending and swap now if no reader is pinned.
    pub(crate) fn commit(&self) {
        let (_, new) = self.update(|s| swap_if_ready((s & !WRITING) | PENDING));
        if new & PENDING != 0 {
            self.deferred_commits.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Try to become this entry's single writer.
    pub(crate) fn claim_writer(&self) -> bool {
        self.writer_claimed
            .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    /// Give up the writer claim.
    pub(crate) fn release_writer(&self) {
        self.writer_claimed.store(0, Ordering::Release);
    }

    pub(crate) fn deferred_commits(&self) -> u64 {
        self.deferred_commits.load(Ordering::Relaxed)
    }
}

/// One ledger value of schema `T`, double-buffered.
pub struct Entry<T: Schema> {
    header: EntryHeader,
    slots: [UnsafeCell<T>; 2],
}

// SAFETY: all shared mutation goes through the header's atomics, and the state machine
// guarantees a slot is never written while it can be read (see module docs).
unsafe impl<T: Schema> Sync for Entry<T> {}

impl<T: Schema> Entry<T> {
    /// Create an entry whose front and back buffers both start as `initial`.
    #[must_use]
    pub const fn new(initial: T) -> Self {
        Self {
            header: EntryHeader::new(),
            slots: [UnsafeCell::new(initial), UnsafeCell::new(initial)],
        }
    }

    /// Create an entry whose buffers are all zero bytes: the initial value of every
    /// entry in [`crate::ledger::LEDGER`].
    ///
    /// The whole entry, header included, is zero bytes, so a `static` built from it is
    /// placed in the executable's zero-fill section and costs no space on disk.
    #[must_use]
    pub const fn zeroed() -> Self {
        Self {
            header: EntryHeader::new(),
            // SAFETY: `Schema` requires `FromZeros`, so all-zero bytes are a valid `T`.
            slots: [
                UnsafeCell::new(unsafe { std::mem::zeroed() }),
                UnsafeCell::new(unsafe { std::mem::zeroed() }),
            ],
        }
    }

    /// Pin the front buffer for reading. Hold the guard for the length of a function
    /// call; dropping it releases the pin (and may publish a pending commit).
    #[must_use]
    pub fn pin(&self) -> ReadGuard<'_, T> {
        let idx = self.header.pin();
        ReadGuard { entry: self, idx }
    }

    /// Claim the single writer for this entry.
    ///
    /// # Errors
    ///
    /// [`WriterBusy`] if another writer holds it; it is released when that writer drops.
    pub fn writer(&self) -> Result<Writer<'_, T>, WriterBusy> {
        if self.header.claim_writer() {
            Ok(Writer { entry: self })
        } else {
            Err(WriterBusy)
        }
    }

    /// How many commits could not be published immediately because readers were
    /// pinning the front buffer.
    #[must_use]
    pub fn deferred_commits(&self) -> u64 {
        self.header.deferred_commits()
    }
}

impl<T: Schema + Default> Default for Entry<T> {
    fn default() -> Self {
        Self::new(T::default())
    }
}

/// A pinned, read-only view of an entry's front buffer.
pub struct ReadGuard<'a, T: Schema> {
    entry: &'a Entry<T>,
    idx: usize,
}

impl<T: Schema> Deref for ReadGuard<'_, T> {
    type Target = T;

    fn deref(&self) -> &T {
        // SAFETY: slot `idx` was the front when pinned. Swaps require zero readers and
        // the writer only writes the back, so this slot is never written while pinned.
        unsafe { &*self.entry.slots[self.idx].get() }
    }
}

impl<T: Schema> Drop for ReadGuard<'_, T> {
    fn drop(&mut self) {
        self.entry.header.unpin();
    }
}

/// The single writer of an entry. Releases its claim when dropped.
pub struct Writer<'a, T: Schema> {
    entry: &'a Entry<T>,
}

impl<'a, T: Schema> Writer<'a, T> {
    /// Start writing the back buffer in place. The write is committed when the
    /// returned guard is dropped.
    ///
    /// The back buffer still holds an older value, so overwrite every field you need.
    pub fn begin(&mut self) -> WriteGuard<'_, 'a, T> {
        let idx = self.entry.header.begin_write();
        WriteGuard { writer: self, idx }
    }

    /// Replace the whole value and commit it.
    pub fn write(&mut self, value: T) {
        *self.begin() = value;
    }
}

impl<T: Schema> Drop for Writer<'_, T> {
    fn drop(&mut self) {
        self.entry.header.release_writer();
    }
}

/// Mutable access to the back buffer; commits on drop.
pub struct WriteGuard<'w, 'a, T: Schema> {
    writer: &'w mut Writer<'a, T>,
    idx: usize,
}

impl<T: Schema> Deref for WriteGuard<'_, '_, T> {
    type Target = T;

    fn deref(&self) -> &T {
        // SAFETY: see `deref_mut`; the back buffer is exclusively ours while writing.
        unsafe { &*self.writer.entry.slots[self.idx].get() }
    }
}

impl<T: Schema> DerefMut for WriteGuard<'_, '_, T> {
    fn deref_mut(&mut self) -> &mut T {
        // SAFETY: slot `idx` is the back buffer. Readers only pin the front, and the
        // `writing` bit blocks any swap until this guard commits, so nothing else can
        // access it. `&mut Writer` makes this guard unique on the Rust side.
        unsafe { &mut *self.writer.entry.slots[self.idx].get() }
    }
}

impl<T: Schema> Drop for WriteGuard<'_, '_, T> {
    fn drop(&mut self) {
        self.writer.entry.header.commit();
    }
}
