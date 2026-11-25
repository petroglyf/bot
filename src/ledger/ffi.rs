//! C ABI for the ledger, exported to C++ through `include/ledger.h`.
//!
//! The API is type-erased: C++ passes an opaque `EntryHeader*` and casts the returned
//! slot pointers to the schema struct it expects. The RAII wrappers in
//! `include/ledger.hpp` (`ledger::ReadGuard<T>`, `ledger::Writer<T>`) handle the casts
//! and the pin/unpin and claim/release pairing.

use std::alloc::{alloc_zeroed, dealloc, Layout};
use std::ffi::{c_char, c_void, CStr};
use std::mem::{align_of, size_of};
use std::ptr::null_mut;

use super::entry::EntryHeader;
use super::schema::SCHEMA_SIZES;

/// Round `n` up to a multiple of `align` (a power of two).
fn round_up(n: usize, align: usize) -> usize {
    (n + align - 1) & !(align - 1)
}

/// Allocate an entry with two zeroed slots of `slot_size` bytes.
///
/// Returns null if `slot_size` is 0, `slot_align` is not a power of two, or the
/// allocation fails. Free it with [`ledger_entry_free`].
#[no_mangle]
pub extern "C" fn ledger_entry_new(slot_size: usize, slot_align: usize) -> *mut EntryHeader {
    if slot_size == 0 || !slot_align.is_power_of_two() {
        return null_mut();
    }
    let offset = round_up(size_of::<EntryHeader>(), slot_align);
    let stride = round_up(slot_size, slot_align);
    let align = slot_align.max(align_of::<EntryHeader>());
    let (Ok(offset32), Ok(stride32), Ok(align32)) = (
        u32::try_from(offset),
        u32::try_from(stride),
        u32::try_from(align),
    ) else {
        return null_mut();
    };
    let Some(total) = stride.checked_mul(2).and_then(|s| s.checked_add(offset)) else {
        return null_mut();
    };
    let Ok(layout) = Layout::from_size_align(total, align) else {
        return null_mut();
    };

    // SAFETY: `layout` has a non-zero size. Zeroed memory is a valid initial value for
    // every schema (they are all `FromBytes`), and the header is written in place below.
    unsafe {
        // `layout.align()` is at least `align_of::<EntryHeader>()`, so this cast is aligned.
        #[allow(clippy::cast_ptr_alignment)]
        let ptr = alloc_zeroed(layout).cast::<EntryHeader>();
        if !ptr.is_null() {
            ptr.write(EntryHeader::new(offset32, stride32, total as u64, align32));
        }
        ptr
    }
}

/// Free an entry allocated by [`ledger_entry_new`]. A null pointer, or a handle to an
/// entry owned by a Rust `Entry<T>`, is ignored.
///
/// # Safety
///
/// `entry` must be null or a live handle, and no other thread may be using it.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_free(entry: *mut EntryHeader) {
    if entry.is_null() {
        return;
    }
    // SAFETY: the caller guarantees `entry` is live and unused elsewhere.
    unsafe {
        let (size, align) = ((*entry).alloc_size, (*entry).alloc_align);
        // Size 0 means a Rust `Entry<T>` owns the memory. The size always fits `usize`
        // because `ledger_entry_new` computed it as one.
        let Ok(size @ 1..) = usize::try_from(size) else {
            return;
        };
        let layout = Layout::from_size_align_unchecked(size, align as usize);
        dealloc(entry.cast::<u8>(), layout);
    }
}

/// Pin the front buffer for reading and return a pointer to it. The pointer stays
/// valid and unchanged until the matching [`ledger_entry_unpin`].
///
/// # Safety
///
/// `entry` must be a live handle. Every pin must be paired with exactly one unpin.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_pin(entry: *mut EntryHeader) -> *const c_void {
    // SAFETY: the caller guarantees `entry` is live; the slot index comes from `pin`.
    unsafe {
        let idx = (*entry).pin();
        EntryHeader::slot_ptr(entry, idx).cast_const().cast()
    }
}

/// Release one pin. If this was the last reader and a commit is pending, the buffers
/// swap here.
///
/// # Safety
///
/// `entry` must be a live handle with an outstanding pin from this caller.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_unpin(entry: *mut EntryHeader) {
    // SAFETY: the caller guarantees `entry` is live.
    unsafe { (*entry).unpin() }
}

/// Try to become the entry's single writer. Returns `false` if another writer holds it.
///
/// # Safety
///
/// `entry` must be a live handle.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_claim_writer(entry: *mut EntryHeader) -> bool {
    // SAFETY: the caller guarantees `entry` is live.
    unsafe { (*entry).claim_writer() }
}

/// Give up the writer claim.
///
/// # Safety
///
/// `entry` must be a live handle whose writer claim is held by this caller.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_release_writer(entry: *mut EntryHeader) {
    // SAFETY: the caller guarantees `entry` is live.
    unsafe { (*entry).release_writer() }
}

/// Start a write and return a pointer to the back buffer to fill in place. It still
/// holds an older value. Finish with [`ledger_entry_write_commit`].
///
/// # Safety
///
/// `entry` must be a live handle, and the caller must hold the writer claim.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_write_begin(entry: *mut EntryHeader) -> *mut c_void {
    // SAFETY: the caller guarantees `entry` is live and that it is the only writer.
    unsafe {
        let idx = (*entry).begin_write();
        EntryHeader::slot_ptr(entry, idx).cast()
    }
}

/// Commit the write started by [`ledger_entry_write_begin`]. It is published right
/// away if no reader is pinning the front, otherwise when the last reader unpins.
///
/// # Safety
///
/// `entry` must be a live handle with a write in progress by this caller.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_write_commit(entry: *mut EntryHeader) {
    // SAFETY: the caller guarantees `entry` is live.
    unsafe { (*entry).commit() }
}

/// How many commits had to wait for readers before being published.
///
/// # Safety
///
/// `entry` must be a live handle.
#[no_mangle]
pub unsafe extern "C" fn ledger_entry_deferred_commits(entry: *mut EntryHeader) -> u64 {
    // SAFETY: the caller guarantees `entry` is live.
    unsafe { (*entry).deferred_commits() }
}

/// Size in bytes of the registered schema called `name`, or 0 if it is unknown.
/// Used by `ledger::check_layouts()` to verify that C++ and Rust agree.
///
/// # Safety
///
/// `name` must be a valid NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn ledger_schema_size(name: *const c_char) -> usize {
    // SAFETY: the caller guarantees `name` is NUL-terminated.
    let Ok(name) = (unsafe { CStr::from_ptr(name) }).to_str() else {
        return 0;
    };
    SCHEMA_SIZES
        .iter()
        .find(|(n, _)| *n == name)
        .map_or(0, |&(_, size)| size)
}
