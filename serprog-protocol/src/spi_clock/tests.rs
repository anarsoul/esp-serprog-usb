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
