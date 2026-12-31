//! Allocation-free single-slot configuration mailbox backed by a shared-writer
//! [`Seqlock`] and an applied sequence counter.

use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};

use super::seqlock::{ReadContended, Seqlock, SeqlockField, SharedWriter, ZeroableSeqlockStorage};
use crate::pin_init;

/// An allocation-free mailbox for staging configuration updates from shared
/// contexts (such as app-data or custom-config callbacks) and applying them on
/// a single consumer thread.
///
/// The underlying [`Seqlock`]'s own even sequence counter tracks staged
/// generations (`0` initially, advancing by `2` on every write). Every read
/// loads `applied_seq` with `Ordering::Acquire` before checking the seqlock
/// sequence so a concurrent [`Self::mark_applied`] cannot cause a
/// generation-inversion race. Idle polls skip loading `T`.
pub struct ConfigMailbox<T: SeqlockField> {
    staged: Seqlock<T, SharedWriter>,
    applied_seq: AtomicU32,
}

/// A stable mailbox read. Only [`ConfigMailbox::snapshot_into`] can create it,
/// so a contended read cannot be mistaken for an empty mailbox.
pub struct MailboxSnapshot<'a, T: SeqlockField> {
    mailbox: &'a ConfigMailbox<T>,
    pending: Option<(u32, &'a T)>,
}

impl<T: SeqlockField> MailboxSnapshot<'_, T> {
    /// Offer the pending value until `apply` accepts it. Acceptance retires
    /// only this generation, even if another writer has already replaced it.
    pub fn apply_if(&mut self, apply: impl FnOnce(&T) -> bool) {
        if let Some((seq, _)) = self.pending.take_if(|(_, value)| apply(value)) {
            self.mailbox.mark_applied(seq);
        }
    }
}

impl<T: SeqlockField> ConfigMailbox<T> {
    /// Construct a new mailbox with `initial` stored as already applied
    /// (`sequence == applied_seq == 0`).
    #[must_use]
    pub fn new(initial: T) -> Self {
        Self {
            staged: Seqlock::new_shared(initial),
            applied_seq: AtomicU32::new(0),
        }
    }

    /// Initialize a mailbox directly in place with all-zero atomic storage and
    /// `applied_seq == 0` (no pending entry).
    ///
    /// Returns [`pin_init::ZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks emit zero per-field
    /// initialization writes.
    #[must_use]
    pub fn init_in_place_zeroed() -> impl pin_init::AlreadyZeroedInit<Self>
    where
        T::Storage: ZeroableSeqlockStorage,
    {
        pin_init::ZeroedInit::new()
    }

    /// Atomically inspect any currently unapplied entry and optionally stage a
    /// replacement while holding the shared write guard.
    ///
    /// Loads `applied_seq` with `Ordering::Acquire` before reading `staged`,
    /// populating `slot` with `Some(payload)` iff a staged entry distinct from
    /// `applied_seq` is present. Reusing the single `slot` keeps stack usage to
    /// one `Option<T>`. When `f` returns `(true, ret)` with `slot == Some(val)`,
    /// `val` is published and advances the sequence counter; when `f` returns
    /// `(false, ret)` (or leaves `slot == None`), nothing is written.
    pub fn stage_with<R>(&self, f: impl FnOnce(&mut Option<T>) -> (bool, R)) -> R {
        self.staged.with_shared_writer(|writer| {
            let mut slot = self.with_unapplied(|_, value| *value);
            let (commit, ret) = f(&mut slot);
            if commit && let Some(ref payload) = slot {
                let _ = writer.write_ref_seq(payload);
            }
            ret
        })
    }

    /// Unconditionally stage `value` by reference and return its assigned
    /// sequence number without reading back the previous payload.
    pub fn stage_ref(&self, value: &T) -> u32 {
        self.staged
            .with_shared_writer(|writer| writer.write_ref_seq(value))
    }

    /// Unconditionally stage `value` and return its assigned sequence number.
    pub fn stage(&self, value: T) -> u32 {
        self.stage_ref(&value)
    }

    /// Return the currently unapplied `(seq, payload)` snapshot, or `None` if
    /// no update is pending or all read attempts contended.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn read_unapplied(&self) -> Option<(u32, T)> {
        self.with_unapplied(|seq, value| (seq, *value))
    }

    /// Borrow a stable mailbox snapshot in caller-owned scratch, including
    /// when the applied generation is already current.
    ///
    /// # Errors
    ///
    /// Returns [`ReadContended`] if every read overlapped a write.
    #[inline]
    pub fn snapshot_into<'a>(
        &'a self,
        scratch: &'a mut MaybeUninit<T>,
    ) -> Result<MailboxSnapshot<'a, T>, ReadContended> {
        let applied = self.applied_seq.load(Ordering::Acquire);
        let pending = self
            .staged
            .read_snapshot(applied, scratch)?
            .map(|(seq, value)| (seq, &*value));
        Ok(MailboxSnapshot {
            mailbox: self,
            pending,
        })
    }

    /// Inspect the currently unapplied `(seq, &payload)` by reference without
    /// returning a copy of `T` to the caller's stack.
    ///
    /// Returns `None` without calling `f` if no update is pending or all read
    /// attempts contended.
    #[must_use]
    pub fn with_unapplied<R>(&self, f: impl FnOnce(u32, &T) -> R) -> Option<R> {
        let mut scratch = MaybeUninit::uninit();
        let (seq, value) = self.pending_into(&mut scratch)?;
        Some(f(seq, value))
    }

    // Keep the pending-only read independent of the callback type so ARM
    // callers for the same payload can share the generated code.
    fn pending_into<'a>(&'a self, scratch: &'a mut MaybeUninit<T>) -> Option<(u32, &'a T)> {
        self.snapshot_into(scratch).ok()?.pending
    }

    /// Record `seq` as applied (`Ordering::Release`).
    ///
    /// Call only from the single consumer with a sequence number previously
    /// returned by [`Self::read_unapplied`] or [`Self::with_unapplied`].
    pub fn mark_applied(&self, seq: u32) {
        self.applied_seq.store(seq, Ordering::Release);
    }

    /// Return the last applied sequence number (`Ordering::Acquire`).
    #[must_use]
    pub fn applied_sequence(&self) -> u32 {
        self.applied_seq.load(Ordering::Acquire)
    }

    /// Simulate a writer interrupted during publication in tests.
    #[cfg(any(test, feature = "test-support"))]
    pub fn with_write_in_progress_for_test<R>(&self, f: impl FnOnce() -> R) -> R {
        self.staged.with_write_in_progress_for_test(f)
    }
}

#[cfg(test)]
mod tests {
    use super::ConfigMailbox;

    #[test]
    fn send_sync_and_initial_empty_state() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<ConfigMailbox<u32>>();
        assert_send_sync::<ConfigMailbox<[u8; 8]>>();

        let mailbox = ConfigMailbox::new(42_u32);
        assert_eq!(mailbox.applied_sequence(), 0);
        assert_eq!(mailbox.read_unapplied(), None);
        assert_eq!(mailbox.with_unapplied(|seq, &val| (seq, val)), None);
    }

    #[test]
    fn init_in_place_zeroed_starts_empty_and_accepts_stage() {
        use crate::pin_init::{self, Init as _};

        let init = ConfigMailbox::<[u32; 2]>::init_in_place_zeroed();
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for
        // `ConfigMailbox<[u32; 2]>`, and `__init` is infallible so `storage`
        // is initialized on return.
        let mailbox = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };

        assert_eq!(mailbox.applied_sequence(), 0);
        assert_eq!(mailbox.read_unapplied(), None);
        assert_eq!(mailbox.with_unapplied(|seq, &val| (seq, val)), None);

        let seq = mailbox.stage([7, 9]);
        assert_ne!(seq, 0);
        assert_eq!(mailbox.read_unapplied(), Some((seq, [7, 9])));
        assert_eq!(
            mailbox.with_unapplied(|s, &val| (s, val)),
            Some((seq, [7, 9]))
        );
    }

    #[test]
    fn empty_mailbox_produces_a_snapshot_but_contention_does_not() {
        let mailbox = ConfigMailbox::new(0_u32);
        let mut scratch = core::mem::MaybeUninit::uninit();
        let mut empty = mailbox.snapshot_into(&mut scratch).expect("stable read");
        empty.apply_if(|_| panic!("empty mailbox offered a value"));
        mailbox.with_write_in_progress_for_test(|| {
            assert!(matches!(
                mailbox.snapshot_into(&mut scratch),
                Err(super::ReadContended)
            ));
        });
    }

    #[test]
    fn borrowed_snapshot_survives_replacement_and_only_retires_its_own_sequence() {
        let mailbox = ConfigMailbox::new([0_u32; 24]);
        let mut scratch = core::mem::MaybeUninit::uninit();
        let first = mailbox.stage([1; 24]);
        let mut snapshot = mailbox.snapshot_into(&mut scratch).expect("stable read");
        let next = mailbox.stage([2; 24]);
        snapshot.apply_if(|_| false);
        assert_eq!(mailbox.applied_sequence(), 0);
        snapshot.apply_if(|value| {
            assert_eq!(*value, [1; 24]);
            true
        });
        snapshot.apply_if(|_| panic!("snapshot was already retired"));
        assert_eq!(mailbox.applied_sequence(), first);
        assert_eq!(mailbox.read_unapplied(), Some((next, [2; 24])));
    }

    #[test]
    fn stage_with_sees_previous_unapplied_and_mark_applied_clears_it() {
        let mailbox = ConfigMailbox::new(0_u32);

        let first = mailbox.stage_with(|slot| {
            assert_eq!(*slot, None);
            *slot = Some(10);
            (true, 100)
        });
        assert_eq!(first, 100);
        let (seq1, val1) = mailbox.read_unapplied().expect("first staged entry");
        assert_eq!(val1, 10);
        assert_eq!(
            mailbox.with_unapplied(|seq, &val| (seq, val)),
            Some((seq1, 10))
        );

        let second = mailbox.stage_with(|slot| {
            assert_eq!(*slot, Some(10));
            *slot = Some(25);
            (true, 200)
        });
        assert_eq!(second, 200);
        let (seq2, val2) = mailbox.read_unapplied().expect("second staged entry");
        assert_ne!(seq2, seq1);
        assert_eq!(val2, 25);
        assert_eq!(mailbox.applied_sequence(), 0);

        mailbox.mark_applied(seq2);
        assert_eq!(mailbox.applied_sequence(), seq2);
        assert_eq!(mailbox.read_unapplied(), None);
        assert_eq!(mailbox.with_unapplied(|seq, &val| (seq, val)), None);

        let third = mailbox.stage_with(|slot| {
            assert_eq!(*slot, None);
            *slot = Some(99);
            (true, 300)
        });
        assert_eq!(third, 300);
        let (seq3, val3) = mailbox.read_unapplied().expect("third staged entry");
        assert_ne!(seq3, seq2);
        assert_eq!(val3, 99);
    }

    #[test]
    fn stage_with_rejection_does_not_overwrite_or_advance_sequence() {
        let mailbox = ConfigMailbox::new(0_u32);

        let rejected_empty: Result<(), &'static str> = mailbox.stage_with(|slot| {
            assert_eq!(*slot, None);
            (false, Err("busy"))
        });
        assert_eq!(rejected_empty, Err("busy"));
        assert_eq!(mailbox.read_unapplied(), None);

        let seq1 = mailbox.stage_ref(&55);
        assert_eq!(mailbox.read_unapplied(), Some((seq1, 55)));

        let rejected_busy: Result<(), &'static str> = mailbox.stage_with(|slot| {
            assert_eq!(*slot, Some(55));
            *slot = Some(999);
            (false, Err("still busy"))
        });
        assert_eq!(rejected_busy, Err("still busy"));
        assert_eq!(mailbox.read_unapplied(), Some((seq1, 55)));

        let seq2 = mailbox.stage(77);
        assert_ne!(seq2, seq1);
        assert_eq!(mailbox.read_unapplied(), Some((seq2, 77)));
    }
}
