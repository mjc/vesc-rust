//! Fixed-capacity overwriting byte ring buffer for raw UART RX capture.

/// Fixed-capacity FIFO byte ring buffer that overwrites the oldest byte when full.
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
pub(crate) struct RingBuffer<const N: usize> {
    buf: [u8; N],
    head: usize,
    len: usize,
}

impl<const N: usize> RingBuffer<N> {
    /// Create an empty ring buffer.
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self {
            buf: [0; N],
            head: 0,
            len: 0,
        }
    }

    /// Initialize an empty ring buffer directly in place without staging `[u8; N]` on the stack.
    pub(crate) fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>
    {
        vescpkg_rs::init_in_place!(Self {
            buf: vescpkg_rs::init_zeroed_bytes(),
            head: 0,
            len: 0,
        })
    }

    /// Number of unread bytes currently stored in the ring buffer.
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn len(&self) -> usize {
        self.len
    }

    /// Discard all unread bytes without zeroing the backing array.
    pub(crate) fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    /// Push one byte into the ring buffer, overwriting the oldest byte if full.
    pub(crate) fn push(&mut self, byte: u8) {
        if N == 0 {
            return;
        }
        let tail = self.tail_index();
        if let Some(slot) = self.buf.get_mut(tail) {
            *slot = byte;
        }
        if self.len == N {
            self.head = Self::next_index(self.head);
        } else {
            self.len = self.len.saturating_add(1);
        }
    }

    /// Drain up to `out.len()` unread bytes into `out` in FIFO order.
    pub(crate) fn drain(&mut self, out: &mut [u8]) -> usize {
        let mut written = 0_usize;
        for dst in out {
            if self.len == 0 {
                break;
            }
            if let Some(&byte) = self.buf.get(self.head) {
                *dst = byte;
            }
            self.head = Self::next_index(self.head);
            self.len = self.len.saturating_sub(1);
            written = written.saturating_add(1);
        }
        written
    }

    const fn tail_index(&self) -> usize {
        let sum = self.head.saturating_add(self.len);
        if sum >= N { sum.saturating_sub(N) } else { sum }
    }

    const fn next_index(index: usize) -> usize {
        let next = index.saturating_add(1);
        if next >= N { 0 } else { next }
    }
}

#[cfg(test)]
mod tests {
    use super::RingBuffer;
    use vescpkg_rs::pin_init::PtrPinWith;

    #[test]
    fn pushes_and_drains_in_fifo_order() {
        let mut ring = RingBuffer::<4>::new();
        assert_eq!(ring.len(), 0);
        ring.push(10);
        ring.push(20);
        ring.push(30);
        assert_eq!(ring.len(), 3);

        let mut out = [0_u8; 2];
        assert_eq!(ring.drain(&mut out), 2);
        assert_eq!(out, [10, 20]);
        assert_eq!(ring.len(), 1);

        let mut rest = [0_u8; 4];
        assert_eq!(ring.drain(&mut rest), 1);
        assert_eq!(rest[0], 30);
        assert_eq!(ring.len(), 0);
    }

    #[test]
    fn wraps_around_and_overwrites_oldest_bytes() {
        let mut ring = RingBuffer::<4>::new();
        for b in 1_u8..=6 {
            ring.push(b);
        }
        assert_eq!(ring.len(), 4);

        let mut out = [0_u8; 4];
        assert_eq!(ring.drain(&mut out), 4);
        assert_eq!(out, [3, 4, 5, 6]);
        assert_eq!(ring.len(), 0);

        // Push across wrapped tail after partial drain.
        ring.push(7);
        ring.push(8);
        let mut partial = [0_u8; 1];
        assert_eq!(ring.drain(&mut partial), 1);
        assert_eq!(partial, [7]);
        ring.push(9);
        ring.push(10);
        ring.push(11);
        assert_eq!(ring.len(), 4);
        assert_eq!(ring.drain(&mut out), 4);
        assert_eq!(out, [8, 9, 10, 11]);
    }

    #[test]
    fn clear_and_zero_length_drain_behave_safely() {
        let mut ring = RingBuffer::<4>::new();
        ring.push(0xaa);
        ring.push(0xbb);
        assert_eq!(ring.drain(&mut []), 0);
        assert_eq!(ring.len(), 2);

        ring.clear();
        assert_eq!(ring.len(), 0);
        let mut out = [0_u8; 4];
        assert_eq!(ring.drain(&mut out), 0);
    }

    #[test]
    fn zero_capacity_ring_ignores_pushes() {
        let mut ring = RingBuffer::<0>::new();
        ring.push(0x42);
        assert_eq!(ring.len(), 0);
        let mut out = [0_u8; 2];
        assert_eq!(ring.drain(&mut out), 0);
    }

    #[test]
    fn init_in_place_matches_new() {
        let pinned = std::boxed::Box::pin_with(RingBuffer::<16>::init_in_place()).unwrap();
        assert_eq!(*pinned, RingBuffer::<16>::new());
    }
}
