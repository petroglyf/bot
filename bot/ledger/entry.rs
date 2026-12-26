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
use std::mem::{offset_of, size_of};
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use zerocopy::{FromBytes, Immutable, IntoBytes};

/// An entry's single writer is already claimed (see [`Entry::writer`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("this ledger entry already has a writer")]
pub struct WriterBusy;

/// A type that can be stored in the ledger.
///
/// Implemented automatically for every `#[repr(C)]` struct that derives zerocopy's
/// `FromBytes`, `IntoBytes` and `Immutable`. Those derives reject heap data
/// (`Vec`, `String`, `Box`), references, `bool` and implicit padding, so every schema
/// is fixed-size plain data that C++ can view directly.
pub trait Schema: FromBytes + IntoBytes + Immutable + Copy + Send + Sync + 'static {}

impl<T> Schema for T where T: FromBytes + IntoBytes + Immutable + Copy + Send + Sync + 'static {}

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

/// Shared bookkeeping for one entry. C++ only ever sees this as an opaque handle.
pub struct EntryHeader {
    state: AtomicU64,
    writer_claimed: AtomicU32,
    /// Byte offset from the header to slot 0. Only C++ needs it (Rust reads the slots
    /// through their types), so a Rust [`Entry`] leaves it 0 until
    /// [`Entry::as_handle`]. That keeps a fresh entry all-zero bytes, so the ledger
    /// `static` costs no space in the executable however large it is.
    slot_offset: AtomicU32,
    /// Byte distance between slot 0 and slot 1. Set together with `slot_offset`.
    slot_stride: AtomicU32,
    /// Alignment of an FFI allocation (unused when Rust owns the entry).
    pub(crate) alloc_align: u32,
    /// Size of an FFI allocation, or 0 when the entry is owned by a Rust [`Entry`].
    pub(crate) alloc_size: u64,
    deferred_commits: AtomicU64,
}

impl EntryHeader {
    pub(crate) const fn new(
        slot_offset: u32,
        slot_stride: u32,
        alloc_size: u64,
        alloc_align: u32,
    ) -> Self {
        Self {
            state: AtomicU64::new(0),
            writer_claimed: AtomicU32::new(0),
            slot_offset: AtomicU32::new(slot_offset),
            slot_stride: AtomicU32::new(slot_stride),
            alloc_align,
            alloc_size,
            deferred_commits: AtomicU64::new(0),
        }
    }

    /// Record where the slots are, for C++. Idempotent: always the same two values.
    fn publish_geometry(&self, slot_offset: u32, slot_stride: u32) {
        self.slot_offset.store(slot_offset, Ordering::Release);
        self.slot_stride.store(slot_stride, Ordering::Release);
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

    /// Pointer to slot `idx` of the entry that `this` heads.
    ///
    /// # Safety
    ///
    /// `this` must point to a live header whose pointer provenance covers the whole
    /// entry allocation (header and both slots), and `idx` must be 0 or 1. The handle
    /// must come from [`Entry::as_handle`] or `ledger_entry_new`, which set the slot
    /// geometry.
    pub(crate) unsafe fn slot_ptr(this: *const Self, idx: usize) -> *mut u8 {
        // SAFETY: the caller guarantees `this` is a live header whose geometry is set;
        // the offsets were computed from the entry's layout and stay within it.
        unsafe {
            let header = &*this;
            let offset = header.slot_offset.load(Ordering::Acquire) as usize
                + idx * header.slot_stride.load(Ordering::Acquire) as usize;
            this.cast::<u8>().cast_mut().add(offset)
        }
    }
}

/// One ledger value of schema `T`, double-buffered.
///
/// `#[repr(C)]` keeps the header at offset 0, so [`Entry::as_handle`] can hand the
/// whole entry to C++ as an `EntryHeader*`.
#[repr(C)]
pub struct Entry<T: Schema> {
    header: EntryHeader,
    slots: [UnsafeCell<T>; 2],
}

// SAFETY: all shared mutation goes through the header's atomics, and the state machine
// guarantees a slot is never written while it can be read (see module docs).
unsafe impl<T: Schema> Sync for Entry<T> {}

impl<T: Schema> Entry<T> {
    /// Byte offset from the header to slot 0, for C++.
    const SLOT_OFFSET: u32 = {
        let offset = offset_of!(Self, slots);
        assert!(
            offset <= u32::MAX as usize,
            "entry header offset must fit in u32"
        );
        #[allow(clippy::cast_possible_truncation)] // checked just above
        let offset = offset as u32;
        offset
    };

    /// Byte distance between the two slots, for C++.
    const SLOT_STRIDE: u32 = {
        let size = size_of::<T>();
        assert!(
            size <= u32::MAX as usize,
            "a schema must be under 4 GiB (the entry header stores its size as a u32)"
        );
        #[allow(clippy::cast_possible_truncation)] // checked just above
        let size = size as u32;
        size
    };

    /// Create an entry whose front and back buffers both start as `initial`.
    ///
    /// A schema of 4 GiB or more is a compile error.
    #[must_use]
    pub const fn new(initial: T) -> Self {
        // Evaluate the layout checks for this `T` (they fail the build, not a run).
        let _ = (Self::SLOT_OFFSET, Self::SLOT_STRIDE);
        Self {
            header: EntryHeader::new(0, 0, 0, 0),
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
        let _ = (Self::SLOT_OFFSET, Self::SLOT_STRIDE);
        Self {
            header: EntryHeader::new(0, 0, 0, 0),
            // SAFETY: `Schema` requires `FromBytes`, so all-zero bytes are a valid `T`.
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

    /// Raw handle for C++ (`EntryHeader*`). Valid while this entry is alive and not
    /// moved, so keep it in a `Box`/`Arc` or otherwise pinned in place while C++ holds it.
    #[must_use]
    pub fn as_handle(&self) -> *mut EntryHeader {
        // C++ locates the slots through the header, so record their position before the
        // handle can reach it (a Rust entry starts with the geometry zeroed).
        self.header
            .publish_geometry(Self::SLOT_OFFSET, Self::SLOT_STRIDE);
        // Derived from `self` (not `&self.header`) so the pointer covers both slots.
        std::ptr::from_ref(self).cast::<EntryHeader>().cast_mut()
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
