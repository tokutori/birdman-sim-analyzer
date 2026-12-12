//! Flare phase state machine shared by the state-feedback law
//! and the cascade autopilot.
//!
//! The former form captured the sink rate at the single tick
//! the flare band was first entered
//! (`get_or_insert(sink.max(0.0))`) and latched it for the
//! rest of the flight. That had two defects: entry while
//! climbing (gust, bounce, low launch) latched a zero sink
//! command cap for the whole flare, and a balloon back above
//! the band followed by re-entry kept the stale first-entry
//! value. This machine instead:
//!
//! - tracks a representative sink rate over the preceding
//!   cruise interval (exponential average, 0.4 s), so one
//!   noisy or gust-struck sample cannot set the cap;
//! - floors the cap at a usable value: a non-positive
//!   representative sink means "no cap" (the exponential
//!   command's own 0.35 m/s clamp), never a zero cap;
//! - re-initializes on re-entry after climbing back above
//!   the band (with hysteresis, so band-edge noise does not
//!   chatter the phase).

/// Flare phase of one flight.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FlarePhase {
    /// Above the flare entry band; representative sink is
    /// being tracked.
    #[default]
    Cruise,
    /// Inside the entry lead-in band (flare start + 0.5 m
    /// down to the flare start), where the sink command is
    /// ramped in.
    FlareEntry,
    /// Below the flare start altitude.
    Flare,
    /// At or below the contact altitude; terminal.
    Contact,
}

/// Entry lead-in band height above the flare start (m): the
/// sink command connects over this band instead of stepping.
pub const FLARE_ENTRY_BAND_M: f64 = 0.5;
/// Hysteresis (m) above the entry band before a balloon-up
/// returns the machine to cruise and re-arms entry capture.
/// 0.75 m: estimator altitude oscillation in the flare band
/// must not re-arm capture mid-flare.
const REENTRY_HYSTERESIS_M: f64 = 0.75;
/// Representative-sink averaging time constant (s) over the
/// preceding cruise interval.
const REPRESENTATIVE_SINK_TAU_S: f64 = 0.4;
/// Sink command ceiling (m/s) the exponential command is
/// clamped to; also the "no cap" value when the
/// representative entry sink is non-positive.
pub const SINK_COMMAND_MAX_MPS: f64 = 0.35;

/// Flare state machine: phase, representative cruise sink,
/// and the entry sink cap captured for the current entry.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlareStateMachine {
    phase: FlarePhase,
    representative_sink_mps: Option<f64>,
    entry_sink_cap_mps: Option<f64>,
}

impl FlareStateMachine {
    pub fn new() -> Self {
        Self::default()
    }

    /// Current phase; used by tests and diagnostics.
    #[allow(dead_code)]
    pub fn phase(&self) -> FlarePhase {
        self.phase
    }

    /// True in the entry band, the flare proper, or at
    /// contact altitude (where the sink command applies).
    /// Contact is included: the altitude estimate can cross
    /// the contact altitude before the aircraft does, and
    /// the sink damping must not switch off there.
    pub fn in_flare(&self) -> bool {
        matches!(
            self.phase,
            FlarePhase::FlareEntry | FlarePhase::Flare | FlarePhase::Contact
        )
    }

    /// Entry sink cap (m/s) for the current flare entry, when
    /// in the flare. Never zero: a climbing entry yields the
    /// uncapped ceiling instead of latching a zero command.
    pub fn entry_sink_cap_mps(&self) -> Option<f64> {
        self.entry_sink_cap_mps
    }

    /// Advances the machine one law update. `flare_start_m`
    /// is the schedule's flare start altitude and
    /// `contact_m` the contact altitude, both in the same
    /// altitude reference as `altitude_m`.
    pub fn update(
        &mut self,
        altitude_m: f64,
        sink_mps: f64,
        flare_start_m: f64,
        contact_m: f64,
        dt_s: f64,
    ) -> FlarePhase {
        if altitude_m <= contact_m {
            self.phase = FlarePhase::Contact;
            return self.phase;
        }
        let entry_top_m = flare_start_m + FLARE_ENTRY_BAND_M;
        match self.phase {
            FlarePhase::Cruise => {
                // Representative sink over the preceding
                // interval, tracked only in cruise so flare
                // deceleration cannot drag it down.
                let representative = self.representative_sink_mps.get_or_insert(sink_mps);
                let alpha = dt_s / (REPRESENTATIVE_SINK_TAU_S + dt_s);
                *representative += alpha * (sink_mps - *representative);
                if altitude_m < entry_top_m {
                    self.capture_entry();
                    self.phase = if altitude_m < flare_start_m {
                        FlarePhase::Flare
                    } else {
                        FlarePhase::FlareEntry
                    };
                }
            }
            FlarePhase::FlareEntry | FlarePhase::Flare => {
                if altitude_m > entry_top_m + REENTRY_HYSTERESIS_M {
                    // Ballooned back into cruise: re-arm, so
                    // the next entry captures a fresh
                    // representative sink instead of reusing
                    // the stale first entry.
                    self.phase = FlarePhase::Cruise;
                    self.entry_sink_cap_mps = None;
                    self.representative_sink_mps = Some(sink_mps);
                } else {
                    self.phase = if altitude_m < flare_start_m {
                        FlarePhase::Flare
                    } else {
                        FlarePhase::FlareEntry
                    };
                }
            }
            FlarePhase::Contact => {
                // Not latched: an altitude estimate below the
                // contact altitude can be noise, prediction
                // overshoot, or a bounce. Rising back above it
                // resumes the flare (the entry cap is kept;
                // only a balloon into cruise re-arms capture).
                if altitude_m > contact_m + 0.10 {
                    self.phase = if altitude_m < flare_start_m {
                        FlarePhase::Flare
                    } else if altitude_m < entry_top_m {
                        FlarePhase::FlareEntry
                    } else {
                        FlarePhase::Cruise
                    };
                    if self.phase == FlarePhase::Cruise {
                        self.entry_sink_cap_mps = None;
                        self.representative_sink_mps = Some(sink_mps);
                    }
                }
            }
        }
        self.phase
    }

    fn capture_entry(&mut self) {
        let representative = self.representative_sink_mps.unwrap_or(0.0);
        self.entry_sink_cap_mps = Some(if representative > 0.05 {
            representative.min(SINK_COMMAND_MAX_MPS)
        } else {
            // Climbing or near-level entry: no cap. Latching
            // zero here formerly fixed the sink command at
            // zero for the whole flare.
            SINK_COMMAND_MAX_MPS
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn machine() -> FlareStateMachine {
        FlareStateMachine::new()
    }

    #[test]
    fn climbing_entry_does_not_latch_zero_cap() {
        let mut flare = machine();
        // Cruise while climbing (negative sink), then enter.
        for _ in 0..100 {
            flare.update(5.0, -0.4, 2.0, 1.32, 0.02);
        }
        flare.update(2.4, -0.4, 2.0, 1.32, 0.02);
        assert_eq!(flare.phase(), FlarePhase::FlareEntry);
        assert_eq!(flare.entry_sink_cap_mps(), Some(SINK_COMMAND_MAX_MPS));
    }

    #[test]
    fn cap_uses_preceding_interval_not_entry_sample() {
        let mut flare = machine();
        for _ in 0..200 {
            flare.update(5.0, 0.25, 2.0, 1.32, 0.02);
        }
        // One gust-struck sample at entry must not set the cap.
        flare.update(2.4, 1.2, 2.0, 1.32, 0.02);
        let cap = flare.entry_sink_cap_mps().expect("cap captured");
        assert!(cap < 0.30, "cap {cap} followed the entry sample");
    }

    #[test]
    fn reentry_recaptures_entry_sink() {
        let mut flare = machine();
        for _ in 0..200 {
            flare.update(5.0, 0.30, 2.0, 1.32, 0.02);
        }
        flare.update(2.4, 0.30, 2.0, 1.32, 0.02);
        let first = flare.entry_sink_cap_mps().expect("first cap");
        // Balloon back above the band, cruise slower, re-enter.
        flare.update(3.4, 0.10, 2.0, 1.32, 0.02);
        assert_eq!(flare.phase(), FlarePhase::Cruise);
        assert_eq!(flare.entry_sink_cap_mps(), None);
        for _ in 0..200 {
            flare.update(3.3, 0.10, 2.0, 1.32, 0.02);
        }
        flare.update(2.4, 0.10, 2.0, 1.32, 0.02);
        let second = flare.entry_sink_cap_mps().expect("second cap");
        assert!(second < first - 0.1, "first {first}, second {second}");
    }

    #[test]
    fn contact_is_not_latched_against_estimate_noise() {
        let mut flare = machine();
        for _ in 0..200 {
            flare.update(5.0, 0.25, 2.0, 1.32, 0.02);
        }
        flare.update(2.4, 0.25, 2.0, 1.32, 0.02);
        flare.update(1.30, 0.25, 2.0, 1.32, 0.02);
        assert_eq!(flare.phase(), FlarePhase::Contact);
        assert!(flare.in_flare(), "sink damping stays on at contact");
        // Estimate recovers above contact: flare resumes with
        // the same entry cap.
        let cap = flare.entry_sink_cap_mps();
        flare.update(1.60, 0.25, 2.0, 1.32, 0.02);
        assert_eq!(flare.phase(), FlarePhase::Flare);
        assert_eq!(flare.entry_sink_cap_mps(), cap);
    }
}
