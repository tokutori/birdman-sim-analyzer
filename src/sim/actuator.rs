//! Actuator layer: servo lag/rate/angle limits and backlash on the
//! incidence requests, plus the elevator trim drag the physics
//! hybrid tail proxy does not contain.

/// Servo actuator parameters for one incidence channel.
#[derive(Clone, Copy, Debug)]
pub struct ServoParams {
    /// First-order lag time constant (s). A hobby servo of the
    /// 60 deg / 0.15 s class, loaded by the linkage, is represented
    /// by tau = 0.06 s.
    pub tau_s: f64,
    /// Rate limit (rad/s of incidence). The physics tick already
    /// slew-limits incidence at 1.0 rad/s (the document actuator
    /// limit), so a servo rate of 2.5 rad/s is not the binding
    /// constraint; it is kept explicit so slower servos can be
    /// evaluated by lowering it below the physics limit.
    pub rate_limit_rad_s: f64,
    /// Angle limit (rad), inside the structural stop.
    pub angle_limit_rad: f64,
    /// Linkage backlash half-width (rad): the surface does not move
    /// until the command crosses the dead band around the held
    /// position. 0.5 deg = 0.0087 rad.
    pub backlash_rad: f64,
}

impl ServoParams {
    pub const ELEVATOR: Self = Self {
        tau_s: 0.06,
        rate_limit_rad_s: 2.5,
        angle_limit_rad: 0.19,
        backlash_rad: 0.0087,
    };
    pub const RUDDER: Self = Self {
        tau_s: 0.06,
        rate_limit_rad_s: 2.5,
        angle_limit_rad: 0.06,
        backlash_rad: 0.0087,
    };
}

/// One servo channel: command -> applied incidence through backlash,
/// first-order lag and rate/angle limits, stepped at the physics
/// tick rate.
#[derive(Clone, Copy, Debug)]
pub struct ServoModel {
    params: ServoParams,
    applied_rad: f64,
}

impl ServoModel {
    pub fn new(params: ServoParams) -> Self {
        Self::with_initial(params, 0.0)
    }

    /// Servo already holding `applied_rad` (deck
    /// pre-positioning): the surface starts there, inside the
    /// angle limit, instead of slewing from neutral.
    pub fn with_initial(params: ServoParams, applied_rad: f64) -> Self {
        Self {
            params,
            applied_rad: applied_rad.clamp(-params.angle_limit_rad, params.angle_limit_rad),
        }
    }

    pub fn step(&mut self, command_rad: f64, dt_s: f64) -> f64 {
        let command = command_rad.clamp(-self.params.angle_limit_rad, self.params.angle_limit_rad);
        // Backlash: motion only starts once the command leaves the
        // dead band around the held position, and then tracks the
        // command offset by the band edge.
        let target = if command > self.applied_rad + self.params.backlash_rad {
            command - self.params.backlash_rad
        } else if command < self.applied_rad - self.params.backlash_rad {
            command + self.params.backlash_rad
        } else {
            self.applied_rad
        };
        let alpha = if self.params.tau_s > 0.0 {
            dt_s / (self.params.tau_s + dt_s)
        } else {
            1.0
        };
        let mut next = self.applied_rad + alpha * (target - self.applied_rad);
        let max_step = self.params.rate_limit_rad_s * dt_s;
        next = self.applied_rad + (next - self.applied_rad).clamp(-max_step, max_step);
        self.applied_rad = next.clamp(-self.params.angle_limit_rad, self.params.angle_limit_rad);
        self.applied_rad
    }
}

/// Elevator trim drag: profile-drag growth with deflection,
/// `delta_cd_tail = k_tail * delta_e^2` on the tail area.
///
/// Basis: the physics hybrid tail proxy already carries the tail
/// zero-lift drag (`cd0 = 0.00430` in the document data) and the
/// lift-induced part `CL^2 / (pi AR e)` as actual-minus-reference
/// increments, so deflection already costs induced drag there. What
/// is missing is the profile-drag growth of a deflected plain
/// surface (hinge gap and separation): `k_tail = 0.6` gives
/// `delta_cd_tail = 0.006` at 0.1 rad and 0.024 at the 0.2 rad
/// stop, i.e. about 1.4x and 5.6x the zero-lift value, in line with
/// plain-flap section data at these deflections. Referenced to the
/// wing area the coefficient is
/// `0.6 * S_tail / S_wing = 0.6 * 1.813 / 18.891 = 0.0576`, so at
/// cruise (q S = 1210 N) a 0.1 rad deflection costs about 0.70 N of
/// the roughly 24 N total drag. Sensitivity is evaluated at
/// `k_tail` = 0.3 / 0.6 / 1.2.
///
/// The physics tick accepts no external force, so the analyzer
/// applies this drag as a velocity impulse between ticks (see
/// `simulate`): the state is reconstructed with the datum velocity
/// reduced along the air-relative velocity by `delta_D / m * dt`.
/// Reconstruction resets the tick's pilot-stop latch and internal
/// controller history; in external mode the history is inert, and
/// the latch reset is bounded by a control run with the impulse
/// machinery active at `k_tail = 0`.
#[derive(Clone, Copy, Debug)]
pub struct TrimDrag {
    /// Profile-drag growth coefficient on the tail area.
    pub k_tail: f64,
    /// Horizontal tail area (m²).
    pub tail_area_m2: f64,
}

impl TrimDrag {
    pub const DEFAULT: Self = Self {
        k_tail: 0.6,
        tail_area_m2: 1.813,
    };

    /// Extra drag force (N) at dynamic pressure `q_pa` and elevator
    /// incidence `delta_rad`.
    pub fn force_n(&self, q_pa: f64, delta_rad: f64) -> f64 {
        q_pa * self.tail_area_m2 * self.k_tail * delta_rad * delta_rad
    }
}
