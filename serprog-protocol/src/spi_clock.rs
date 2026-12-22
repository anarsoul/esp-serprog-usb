//! SPI clock divider math, kept free of hardware access so it can be tested on
//! the host.
//!
//! The SPI peripheral produces `source / (pre * n)`, with `pre` in 1..=16 and
//! `n` in 2..=64.

const PRE_MAX: u32 = 16;
const N_MIN: u32 = 2;
const N_MAX: u32 = 64;

/// An SPI clock the hardware can produce exactly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpiClock {
    source_hz: u32,
    divider: u32,
}

impl SpiClock {
    /// The fastest clock not exceeding `requested_hz` and `max_hz`, or the
    /// slowest one available if there is none, as the serprog spec wants.
    pub fn for_request(source_hz: u32, max_hz: u32, requested_hz: u32) -> Self {
        // Zero is reserved in the protocol; just don't divide by it here.
        let target_hz = requested_hz.min(max_hz).max(1);
        // Any smaller divider would overshoot the target.
        let min_divider = source_hz.div_ceil(target_hz).max(N_MIN);

        // Not every divider factors into `pre * n`: take the smallest that does.
        let mut divider = PRE_MAX * N_MAX;
        for pre in min_divider.div_ceil(N_MAX)..=PRE_MAX {
            let n = min_divider.div_ceil(pre).max(N_MIN);
            divider = divider.min(pre * n);
        }

        Self { source_hz, divider }
    }

    /// The resulting frequency, rounded down to whole Hz.
    pub fn actual_hz(&self) -> u32 {
        self.source_hz / self.divider
    }

    /// The frequency to request from a HAL that doesn't exceed its target.
    ///
    /// Rounded up: when the source isn't a multiple of the divider, asking for
    /// [`actual_hz`](Self::actual_hz) would make the HAL pick the next larger
    /// divider.
    pub fn hal_request_hz(&self) -> u32 {
        self.source_hz.div_ceil(self.divider)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    const SOURCE_HZ: u32 = 80_000_000;
    const MAX_HZ: u32 = 40_000_000;
    const MIN_HZ: u32 = 78_125;

    fn clock(requested_hz: u32) -> SpiClock {
        SpiClock::for_request(SOURCE_HZ, MAX_HZ, requested_hz)
    }

    fn is_valid_divider(divider: u32) -> bool {
        (1..=PRE_MAX)
            .any(|pre| divider.is_multiple_of(pre) && (N_MIN..=N_MAX).contains(&(divider / pre)))
    }

    #[test]
    fn exact_frequencies() {
        for hz in [MIN_HZ, 100_000, 1_000_000, 10_000_000, 20_000_000, MAX_HZ] {
            assert_eq!(clock(hz).actual_hz(), hz);
            assert_eq!(clock(hz).hal_request_hz(), hz);
        }
    }

    #[test]
    fn inexact_frequencies_round_down() {
        assert_eq!(clock(30_000_000).actual_hz(), 26_666_666);
        assert_eq!(clock(35_000_000).actual_hz(), 26_666_666);
        assert_eq!(clock(MAX_HZ - 1).actual_hz(), 26_666_666);
        assert_eq!(clock(26_666_666).actual_hz(), 20_000_000);
    }

    #[test]
    fn above_maximum_is_capped() {
        assert_eq!(clock(MAX_HZ + 1).actual_hz(), MAX_HZ);
        assert_eq!(clock(u32::MAX).actual_hz(), MAX_HZ);
    }

    #[test]
    fn below_minimum_uses_the_slowest_clock() {
        for hz in [0, 1, 50_000, MIN_HZ - 1] {
            assert_eq!(clock(hz).actual_hz(), MIN_HZ);
        }
    }

    #[test]
    fn picks_the_fastest_clock_not_exceeding_the_request() {
        let dividers: Vec<u32> = (N_MIN..=PRE_MAX * N_MAX)
            .filter(|&d| is_valid_divider(d))
            .collect();

        // Requests around every achievable frequency cover all the steps.
        for d in &dividers {
            for hz in (SOURCE_HZ / d - 1)..=(SOURCE_HZ / d + 1) {
                let hz = hz.clamp(MIN_HZ, MAX_HZ);
                let c = clock(hz);
                let best = dividers.iter().find(|&&d| SOURCE_HZ.div_ceil(d) <= hz);
                assert_eq!(Some(&c.divider), best, "{hz} Hz");
                assert!(c.actual_hz() <= hz, "{hz} Hz");
            }
        }
    }

    #[test]
    fn hal_request_selects_the_same_divider() {
        for d in (N_MIN..=PRE_MAX * N_MAX).filter(|&d| is_valid_divider(d)) {
            let c = SpiClock {
                source_hz: SOURCE_HZ,
                divider: d,
            };
            assert_eq!(SOURCE_HZ.div_ceil(c.hal_request_hz()), d);
            assert_eq!(clock(c.hal_request_hz()), c);
        }
    }
}
