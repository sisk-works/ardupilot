//! Rust objects in memory of C, and output values through pointers.
//!
//! C gives the memory of each object and calls its init function one time
//! before other threads use it. A pointer that is null, or that points to an
//! object without init, gives `None` or `false`.

use core::sync::atomic::{AtomicU32, Ordering};

/// What is in the memory
#[repr(C)]
#[derive(Debug)]
pub struct Object<T> {
    /// `MAGIC` after init
    magic: AtomicU32,
    inner: T,
}

/// Memory for one object. Use the macro [`memory!`](crate::memory).
///
/// # Safety
/// An `Object<Inner>` fits in the type, and the type has no invalid content.
pub unsafe trait Memory {
    type Inner: Default;
    /// Different for each type, and not 0
    const MAGIC: u32;
}

/// `memory!(Name, words, Inner, magic)`: a C type with 64-bit words as memory for an `Inner`
#[macro_export]
macro_rules! memory {
    ($name:ident, $words:expr, $inner:ty, $magic:expr) => {
        /// Memory for one object. C gives the memory, the content is private.
        #[repr(C)]
        #[derive(Debug)]
        pub struct $name {
            words: [u64; $words],
        }
        const _: () = assert!(
            core::mem::size_of::<$crate::object::Object<$inner>>() <= core::mem::size_of::<$name>()
                && core::mem::align_of::<$crate::object::Object<$inner>>() <= core::mem::align_of::<$name>()
        );
        // SAFETY: the size and the alignment are checked above, and numbers have no invalid content.
        unsafe impl $crate::object::Memory for $name {
            type Inner = $inner;
            const MAGIC: u32 = $magic;
        }
    };
}

/// # Safety
/// `p` is null or points to an `M` that no other thread uses.
pub unsafe fn init<M: Memory>(p: *mut M) -> bool {
    let p: *mut Object<M::Inner> = p.cast();
    if p.is_null() || !p.is_aligned() {
        return false;
    }
    // SAFETY: checked for null and alignment, valid by the function condition. No reference to memory without a value is made.
    unsafe {
        (&raw mut (*p).inner).write(M::Inner::default());
        (&raw mut (*p).magic).write(AtomicU32::new(M::MAGIC));
    }
    true
}

/// # Safety
/// `p` is null or points to an `M` that is zero or had its init, and nobody has a mutable reference to it.
#[must_use]
pub unsafe fn shared<'a, M: Memory>(p: *const M) -> Option<&'a M::Inner> {
    let p: *const Object<M::Inner> = p.cast();
    if p.is_null() || !p.is_aligned() {
        return None;
    }
    // SAFETY: valid by the function condition. An atomic number is good for each content of the memory.
    let magic = unsafe { &(*p).magic };
    // SAFETY: only `init` writes the number, together with a complete object.
    (magic.load(Ordering::Relaxed) == M::MAGIC).then(|| unsafe { &(*p).inner })
}

/// # Safety
/// As for [`shared`], and only one thread uses the object at a time.
#[must_use]
pub unsafe fn unique<'a, M: Memory>(p: *mut M) -> Option<&'a mut M::Inner> {
    // SAFETY: condition of this function.
    unsafe { shared(p.cast_const()) }?;
    let p: *mut Object<M::Inner> = p.cast();
    // SAFETY: `shared` checked the pointer, and no other reference exists by the function condition.
    Some(unsafe { &mut (*p).inner })
}

/// Writes `v` when there is a value and `out` is not null.
///
/// # Safety
/// `out` is null or points to memory for a `T`.
pub unsafe fn put<T>(out: *mut T, v: Option<T>) -> bool {
    match v {
        Some(v) if !out.is_null() && out.is_aligned() => {
            // SAFETY: checked for null and alignment, valid by the function condition.
            unsafe { out.write(v) };
            true
        }
        _ => false,
    }
}

/// # Safety
/// `p` is null or points to `n` values that do not change during the call.
#[must_use]
pub unsafe fn slice<'a, T>(p: *const T, n: u8) -> &'a [T] {
    if p.is_null() || !p.is_aligned() {
        return &[];
    }
    // SAFETY: checked for null and alignment, `n` values are valid by the function condition.
    unsafe { core::slice::from_raw_parts(p, usize::from(n)) }
}
