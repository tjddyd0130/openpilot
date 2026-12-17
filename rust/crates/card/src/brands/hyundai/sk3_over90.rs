//! KIA_EV_SK3 (carrot-wip-tj): timed request cut above 90 degrees (`Sk3Over90Mode`).
//!
//! Two drives on 2026-12-16/17 (132 CF_Mdps_ToiFlt, 100 Hz CAN): this MDPS faults
//! 0.93-0.96 s after it has been applying our torque (CF_Mdps_ToiActive) with the
//! wheel past 90 degrees, whatever torque is asked (it also faulted at |torque| <= 9).
//! While the request is on but the overlay is not active it never faults. After the
//! fault lateral is off for 0.13 s, the overlay latches 0.13 s after the request
//! returns and only at near-zero torque, and the torque then climbs 3 a frame, so
//! past 90 degrees the car gets a 0..250 sawtooth, about a quarter of full torque.
//!
//! Mode 0 keeps that. The modes cut the request before the fault. The first test
//! drive (2026-12-17 noon, 28 cuts) showed the MDPS timer runs from the request bit,
//! not from the overlay: every missed fault came 0.96-0.98 s after the request came
//! back, 0.59-0.97 s after the overlay latched, and no cut made within 0.96 s of
//! the request was followed by a fault. So the frames counted are request frames
//! past 90 degrees, and the cut waits only for the overlay to be active:
//! - 1: one frame, torque held. On that drive all 4 held cuts dropped the overlay.
//!   Two overlay drops after such cuts switch to mode 2.
//! - 2: two frames at zero torque (the generic pattern, at the latch torque). Same
//!   torque as mode 0 at best, without the fault and the lateral dropout.

/// The MDPS timer tolerated dips to 89.5 degrees; counting from 89 only cuts earlier.
pub const ANGLE: f64 = 89.;
/// Request frames past `ANGLE` before a zero-torque cut (fault seen from 96).
const CUT_AT: u32 = 86;
/// Panda (min_valid_request_frames): a request cut with torque needs this many
/// valid request frames before it, so a held cut comes at this count instead.
const PANDA_VALID_FRAMES: u32 = 89;
/// Frames after a cut in which an overlay drop is blamed on the cut.
const WATCH: u32 = 15;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cut {
    None,
    /// Request off this frame, torque as commanded.
    Held,
    /// Request off this frame, torque zero.
    Zero,
}

#[derive(Default)]
pub struct Over90 {
    over: u32,
    requested: u32,
    cutting: u32,
    since_cut: Option<u32>,
    last_held: bool,
    held_drops: u8,
    /// Cuts made and overlay drops seen after held cuts, for the log.
    pub cuts: u32,
    pub drops: u32,
}

impl Over90 {
    /// Shortly after a cut: an overlay that dropped must get zero torque at once.
    pub fn watching(&self) -> bool {
        self.since_cut.is_some()
    }

    /// `mode` is `Sk3Over90Mode`; `lat` the lateral request before any cut.
    pub fn update(&mut self, mode: i32, lat: bool, angle: f64, overlay: bool) -> Cut {
        if !(1..=2).contains(&mode) || !lat {
            self.over = 0;
            self.requested = 0;
            self.cutting = 0;
            self.since_cut = None;
            if !(1..=2).contains(&mode) {
                self.held_drops = 0;
            }
            return Cut::None;
        }
        if let Some(frames) = self.since_cut {
            if !overlay && self.cutting == 0 && self.last_held {
                self.held_drops = self.held_drops.saturating_add(1);
                self.drops = self.drops.saturating_add(1);
                self.last_held = false;
            }
            {
                self.since_cut = (frames < WATCH).then_some(frames + 1);
            }
        }
        if self.cutting > 0 {
            self.cutting -= 1;
            self.over = 0;
            self.requested = 0;
            return Cut::Zero;
        }
        self.over = if angle.abs() >= ANGLE {
            self.over.saturating_add(1)
        } else {
            0
        };
        let held = mode == 1 && self.held_drops < 2;
        let cut_at = if held { PANDA_VALID_FRAMES + 1 } else { CUT_AT };
        // Without the overlay the MDPS does not fault; cut as soon as it is active.
        if self.over < cut_at || !overlay || (held && self.requested < PANDA_VALID_FRAMES) {
            self.requested = self.requested.saturating_add(1);
            return Cut::None;
        }
        self.over = 0;
        self.requested = 0;
        self.cuts = self.cuts.saturating_add(1);
        self.since_cut = Some(0);
        self.last_held = held;
        if held {
            Cut::Held
        } else {
            self.cutting = 1;
            Cut::Zero
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(state: &mut Over90, mode: i32, frames: u32, angle: f64, overlay: bool) -> Vec<Cut> {
        (0..frames)
            .map(|_| state.update(mode, true, angle, overlay))
            .collect()
    }

    #[test]
    fn off_and_below_the_angle_never_cut() {
        let mut state = Over90::default();
        assert!(run(&mut state, 0, 500, 200., true)
            .iter()
            .all(|cut| *cut == Cut::None));
        assert!(run(&mut state, 1, 500, 88.9, true)
            .iter()
            .all(|cut| *cut == Cut::None));
        // request on but the MDPS not applying it: it does not fault
        assert!(run(&mut state, 1, 500, 200., false)
            .iter()
            .all(|cut| *cut == Cut::None));
        assert_eq!(state.cuts, 0);
    }

    #[test]
    fn held_cut_is_one_frame_every_ninety_before_the_fault() {
        let mut state = Over90::default();
        let cuts = run(&mut state, 1, 400, -150., true);
        let at: Vec<usize> = cuts
            .iter()
            .enumerate()
            .filter(|(_, cut)| **cut != Cut::None)
            .map(|(index, _)| index)
            .collect();
        assert_eq!(at, vec![89, 179, 269, 359]);
        assert!(at.iter().all(|index| cuts[*index] == Cut::Held));
        // panda: at least 89 valid request frames between cuts with torque
        assert!(at.windows(2).all(|pair| pair[1] - pair[0] - 1 >= 89));
        assert_eq!(state.drops, 0);
    }

    #[test]
    fn zero_cut_is_two_frames() {
        let mut state = Over90::default();
        let cuts = run(&mut state, 2, 200, 120., true);
        assert_eq!(cuts[85], Cut::Zero);
        assert_eq!(cuts[86], Cut::Zero);
        assert_eq!(cuts[87], Cut::None);
        // the next one 86 request frames after the request came back
        assert_eq!(cuts[171], Cut::None);
        assert_eq!(cuts[172], Cut::Zero);
        assert_eq!(cuts.iter().filter(|cut| **cut == Cut::Zero).count(), 4);
        assert!(!cuts.contains(&Cut::Held));
    }

    #[test]
    fn the_count_runs_from_the_request_not_from_the_late_overlay() {
        let mut state = Over90::default();
        // the overlay latches 40 frames after the request: still cut at 86
        assert!(!run(&mut state, 2, 40, 120., false).contains(&Cut::Zero));
        let cuts = run(&mut state, 2, 50, 120., true);
        assert_eq!(cuts[44], Cut::None);
        assert_eq!(cuts[45], Cut::Zero);
        // the overlay latches after the count is over: cut at once
        let mut state = Over90::default();
        run(&mut state, 2, 120, 120., false);
        assert_eq!(state.update(2, true, 120., true), Cut::Zero);
    }

    #[test]
    fn two_overlay_drops_after_held_cuts_switch_to_zero_cuts() {
        let mut state = Over90::default();
        // the 20 frames without the overlay below count: the request was on
        for at in [89usize, 69] {
            let cuts = run(&mut state, 1, at as u32 + 1, 120., true);
            assert_eq!(cuts.iter().position(|cut| *cut != Cut::None), Some(at));
            assert_eq!(cuts[at], Cut::Held);
            assert!(state.watching());
            // the overlay drops right after the cut and latches again later
            run(&mut state, 1, 20, 120., false);
            assert!(!state.watching());
        }
        assert_eq!(state.drops, 2);
        let cuts = run(&mut state, 1, 91, 120., true);
        assert_eq!(cuts[65], Cut::Zero);
        assert_eq!(cuts[66], Cut::Zero);
        // turning the setting off and on again allows held cuts again
        state.update(0, true, 120., true);
        assert_eq!(run(&mut state, 1, 90, 120., true)[89], Cut::Held);
    }

    #[test]
    fn a_held_cut_needs_the_valid_request_frames_panda_asks_for() {
        let mut state = Over90::default();
        // lateral just came on with the overlay latched: counted, so a held cut is fine
        assert_eq!(run(&mut state, 1, 90, 120., true)[89], Cut::Held);
        // lateral off resets everything
        assert_eq!(state.update(1, false, 120., true), Cut::None);
        assert_eq!(run(&mut state, 1, 89, 120., true)[88], Cut::None);
    }

    #[test]
    fn overlay_surviving_the_cut_is_not_a_drop() {
        let mut state = Over90::default();
        run(&mut state, 1, 300, 120., true);
        assert_eq!(state.cuts, 3);
        assert!(!state.watching() || state.drops == 0);
        assert_eq!(state.drops, 0);
    }
}
