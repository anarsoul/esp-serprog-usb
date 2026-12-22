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
    #[must_use]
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
    #[must_use]
    pub const fn actual_hz(&self) -> u32 {
        self.source_hz / self.divider
    }

    /// The frequency to request from a HAL that doesn't exceed its target.
    ///
    /// Rounded up: when the source isn't a multiple of the divider, asking for
    /// [`actual_hz`](Self::actual_hz) would make the HAL pick the next larger
    /// divider.
    #[must_use]
    pub const fn hal_request_hz(&self) -> u32 {
        self.source_hz.div_ceil(self.divider)
    }
}

#[cfg(test)]
mod tests;
