//! Small fixed-size ring cursor.

/// Cursor for replacing the oldest value in a small fixed-size ring.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FixedRingIndex<const N: usize>(u8);

impl<const N: usize> FixedRingIndex<N> {
    const VALID_LENGTH: () = assert!(N > 0 && N <= 256);

    /// Replace the current slot, advance with wraparound, and return its old value.
    pub fn replace_and_advance<T: Copy>(&mut self, values: &mut [T; N], value: T) -> T {
        let () = Self::VALID_LENGTH;
        let index = usize::from(self.0);
        let Some(slot) = values.get_mut(index) else {
            return value;
        };
        let previous = core::mem::replace(slot, value);
        self.0 = if index.saturating_add(1) == N {
            0
        } else {
            self.0.saturating_add(1)
        };
        previous
    }
}

#[cfg(test)]
mod tests {
    use super::FixedRingIndex;

    #[test]
    fn wraps_around_small_ring() {
        let mut values = [10_u8, 20, 30];
        let mut index = FixedRingIndex::<3>::default();

        assert_eq!(index.replace_and_advance(&mut values, 1), 10);
        assert_eq!(index.replace_and_advance(&mut values, 2), 20);
        assert_eq!(index.replace_and_advance(&mut values, 3), 30);
        assert_eq!(values, [1, 2, 3]);

        // Wrapped back to slot 0.
        assert_eq!(index.replace_and_advance(&mut values, 4), 1);
        assert_eq!(index.replace_and_advance(&mut values, 5), 2);
        assert_eq!(values, [4, 5, 3]);
    }

    #[test]
    fn handles_single_slot_ring() {
        let mut values = [7_u16];
        let mut index = FixedRingIndex::<1>::default();

        assert_eq!(index.replace_and_advance(&mut values, 8), 7);
        assert_eq!(index.replace_and_advance(&mut values, 9), 8);
        assert_eq!(values, [9]);
    }

    #[test]
    fn handles_max_capacity_256_with_wraparound() {
        let mut values = [0_u16; 256];
        for (i, slot) in values.iter_mut().enumerate() {
            *slot = u16::try_from(i).expect("index fits in u16");
        }
        let mut index = FixedRingIndex::<256>::default();

        for i in 0_u16..256 {
            let next = i.wrapping_add(1_000);
            assert_eq!(index.replace_and_advance(&mut values, next), i);
        }
        for i in 0_u16..256 {
            let expected = i.wrapping_add(1_000);
            let next = i.wrapping_add(2_000);
            assert_eq!(index.replace_and_advance(&mut values, next), expected);
        }
        assert_eq!(values[0], 2_000);
        assert_eq!(values[255], 2_255);
    }
}
