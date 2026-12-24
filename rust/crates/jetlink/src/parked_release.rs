//! Lets a phone sleep while the car is parked.
//!
//! The comma stays on after the ignition is turned off and used to keep its
//! USB session with the phone, polling it every 2 s. A phone left plugged in
//! overnight ran flat in about four hours with its screen off (2026-12-23).
//! After [`HOLD`] parked, the gadget is unbound: the phone sees the device
//! leave although the cable stays in. It is bound again when the car starts,
//! or when the cable is pulled and plugged in again.
//!
//! Only a peer that identified itself as an Android phone is released. A
//! Jetson has its own supply and takes updates and models while parked.
use std::time::{Duration, Instant};

/// Parked with the cable in for this long before the phone is released.
pub const HOLD: Duration = Duration::from_secs(5 * 60);
/// A model still loading or uploading may keep the link this long, no longer.
pub const BUSY_LIMIT: Duration = Duration::from_secs(30 * 60);

#[derive(Clone, Copy, Debug)]
pub struct Observation {
    /// `IsOffroad and not IsOnroad`.
    pub parked: bool,
    /// The cable is in, by the Type-C role; independent of the gadget.
    pub attached: bool,
    /// The current session's peer is an Android phone.
    pub phone: bool,
    /// The session is loading or updating a model.
    pub busy: bool,
}

#[derive(Default)]
pub struct ParkedRelease {
    /// Since when the car is parked and the cable is in, both at once.
    since: Option<Instant>,
    /// A phone answered on this cable; kept while its session is down.
    phone: bool,
    released: bool,
}

impl ParkedRelease {
    /// Whether the USB link must be down now.
    pub fn step(&mut self, now: Instant, seen: Observation) -> bool {
        if !seen.attached {
            *self = Self::default();
            return false;
        }
        self.phone |= seen.phone;
        if !seen.parked {
            self.since = None;
            self.released = false;
            return false;
        }
        let since = *self.since.get_or_insert(now);
        if !self.released && self.phone {
            let limit = if seen.busy { BUSY_LIMIT } else { HOLD };
            self.released = now.saturating_duration_since(since) >= limit;
        }
        self.released
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PARKED: Observation = Observation {
        parked: true,
        attached: true,
        phone: true,
        busy: false,
    };
    const DRIVING: Observation = Observation {
        parked: false,
        ..PARKED
    };
    /// What the daemon sees after the release: no session, so no peer.
    const DOWN: Observation = Observation {
        phone: false,
        ..PARKED
    };

    #[test]
    fn releases_after_the_hold_and_returns_with_the_ignition() {
        let start = Instant::now();
        let mut policy = ParkedRelease::default();
        assert!(!policy.step(start, PARKED));
        assert!(!policy.step(start + HOLD - Duration::from_millis(1), PARKED));
        assert!(policy.step(start + HOLD, PARKED));
        assert!(
            policy.step(start + HOLD * 100, DOWN),
            "stays down all night"
        );
        assert!(!policy.step(
            start + HOLD * 100,
            Observation {
                parked: false,
                ..DOWN
            }
        ));
        // The next stop counts from its own start.
        let stop = start + HOLD * 101;
        assert!(!policy.step(stop, PARKED));
        assert!(!policy.step(stop + HOLD / 2, PARKED));
        assert!(policy.step(stop + HOLD, PARKED));
    }

    #[test]
    fn never_releases_while_driving() {
        let start = Instant::now();
        let mut policy = ParkedRelease::default();
        for minute in 0..600 {
            assert!(!policy.step(start + Duration::from_secs(60 * minute), DRIVING));
        }
    }

    #[test]
    fn replugging_gives_a_new_session() {
        let start = Instant::now();
        let mut policy = ParkedRelease::default();
        policy.step(start, PARKED);
        assert!(policy.step(start + HOLD, PARKED));
        let unplugged = Observation {
            attached: false,
            ..DOWN
        };
        assert!(!policy.step(start + HOLD, unplugged));
        let replug = start + HOLD * 3;
        assert!(!policy.step(replug, DOWN));
        assert!(!policy.step(replug + HOLD / 2, PARKED));
        assert!(policy.step(replug + HOLD, PARKED));
    }

    #[test]
    fn a_peer_that_is_not_a_phone_is_never_released() {
        let start = Instant::now();
        let mut policy = ParkedRelease::default();
        policy.step(start, DOWN);
        assert!(!policy.step(start + HOLD * 100, DOWN));
    }

    #[test]
    fn a_phone_whose_session_dropped_is_still_released() {
        let start = Instant::now();
        let mut policy = ParkedRelease::default();
        policy.step(start, PARKED);
        assert!(!policy.step(start + HOLD / 2, DOWN));
        assert!(policy.step(start + HOLD, DOWN));
    }

    #[test]
    fn a_loading_model_delays_the_release_only_up_to_the_limit() {
        let start = Instant::now();
        let busy = Observation {
            busy: true,
            ..PARKED
        };
        let mut policy = ParkedRelease::default();
        policy.step(start, busy);
        assert!(!policy.step(start + HOLD, busy));
        assert!(!policy.step(start + BUSY_LIMIT - Duration::from_secs(1), busy));
        assert!(policy.step(start + BUSY_LIMIT, busy));
    }
}
