//! Fault injection layer for the "250 m no matter what"
//! division (see `docs/survival-250.md`).
//!
//! [`FaultSpec`] is orthogonal to the division definition: a
//! division constrains which data a controller may obtain and
//! which actuators it may move, while a fault spec describes
//! how the plant, sensors, actuators and environment deviate
//! from their nominal behaviour in one evaluation cell. The
//! same fault spec is applied to every controller, so the
//! comparison prices fault tolerance, not fault luck.
//!
//! Fault families, longitudinal (pitch) only for now; the
//! channel enums are the extension point for rudder/crosswind
//! axes later:
//!
//! - Sensor faults on the pitot, altimeter and IMU channels:
//!   unavailable (invalid flag value), stuck at zero / at the
//!   raw maximum / at NaN, frozen at the onset value (the
//!   plausible-looking hang), dropout (held samples), added
//!   noise and added delay. Each has an onset time; an onset
//!   of 0 is a pre-launch fault.
//! - Actuator faults on the elevator: reversed wiring
//!   (pre-launch only; a mid-flight reversal is not a physical
//!   wiring fault), mid-flight stuck surface, and gain loss
//!   (linkage slip / torque shortage).
//! - Plant/environment faults: extreme centre-of-gravity
//!   offset unknown to the controller, wind shear and gust
//!   scaling, and a distance-triggered local vertical-wind
//!   cell (downdraft / updraft / longitudinal vortex) placed
//!   so the aircraft must pass through it. The runner logs
//!   the exposure actually received, so "avoided it by luck"
//!   is distinguishable from "tolerated it".
//!
//! Composite presets are just fault specs with several fields
//! set; the survival suite defines them per level.

use crate::control::SensorFrame;
use crate::sim::environment::Rng;
use crate::sim::realworld::AircraftVariations;

/// Which longitudinal sensor channel a fault corrupts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorChannel {
    /// Pitot airspeed (and the headwind estimate derived
    /// from it).
    Pitot,
    /// Rangefinder altitude.
    Altimeter,
    /// IMU pitch rate, pitch attitude and vertical specific
    /// force.
    Imu,
}

/// How a sensor channel fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorFaultKind {
    /// No valid data: the frame carries NaN (the driver's
    /// invalid flag) from the onset.
    Unavailable,
    /// Output stuck at zero.
    StuckZero,
    /// Output stuck at the raw-register maximum (the
    /// `2^32 - 1` class of failure).
    StuckMax,
    /// Output stuck at NaN while the driver still reports
    /// the channel present.
    StuckNan,
    /// Output frozen at the last pre-onset value: the
    /// plausible-looking hang that range checks pass.
    Freeze,
    /// Samples dropped with probability `magnitude` per
    /// tick; the last delivered value is held.
    Dropout,
    /// Added noise: extra 1-sigma noise of `magnitude`
    /// times the channel's nominal noise sigma.
    AddedNoise,
    /// Added transport delay of `magnitude` seconds.
    AddedDelay,
    /// Constant bias of `magnitude` (channel units) added
    /// from the onset: the plausible lie (pitot partial
    /// blockage, altimeter datum error, IMU gyro bias).
    /// FHA/FMEA gap closure: range/jump/freeze checks all
    /// pass a bias, so it is the guard's hardest case.
    Bias,
    /// Constant pitch-attitude bias of `magnitude` rad
    /// added from the onset (IMU mounting misalignment /
    /// attitude-estimator offset). Separate from `Bias`
    /// because the IMU channel carries two quantities with
    /// different units and failure effects: gyro bias
    /// (rad/s, priced by `Bias`) drives the rate damper,
    /// attitude bias (rad) shifts the alpha proxy and the
    /// attitude loop. Only meaningful on the IMU channel.
    AttitudeBias,
}

/// One sensor fault. `magnitude` is kind-specific (dropout
/// probability, noise scale, delay seconds; unused otherwise).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorFault {
    pub channel: SensorChannel,
    pub kind: SensorFaultKind,
    /// Onset time (s since exit); 0 is pre-launch.
    pub onset_s: f64,
    pub magnitude: f64,
}

impl SensorFault {
    pub const fn new(channel: SensorChannel, kind: SensorFaultKind, onset_s: f64) -> Self {
        Self {
            channel,
            kind,
            onset_s,
            magnitude: 0.0,
        }
    }

    pub const fn with_magnitude(mut self, magnitude: f64) -> Self {
        self.magnitude = magnitude;
        self
    }
}

/// How the elevator actuator fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActuatorFaultKind {
    /// Reversed wiring / linkage: the surface moves opposite
    /// the demand. Pre-launch only (onset is ignored and the
    /// fault is active from exit).
    Reversed,
    /// Surface stuck at the incidence held at the onset
    /// (servo stall, linkage jam).
    Stuck,
    /// Gain loss: applied incidence deviation scaled by
    /// `magnitude` from the onset (linkage slip, voltage
    /// sag, torque shortage).
    GainLoss,
    /// Servo runaway: from the onset the demand is driven
    /// to `magnitude` rad (the incidence limit, sign
    /// included) regardless of the law. FHA/FMEA gap
    /// closure: stuck holds a plausible incidence, runaway
    /// holds the worst one.
    Runaway,
}

/// One elevator actuator fault.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActuatorFault {
    pub kind: ActuatorFaultKind,
    /// Onset time (s since exit); ignored for `Reversed`.
    pub onset_s: f64,
    /// Gain scale for `GainLoss`; unused otherwise.
    pub magnitude: f64,
}

impl ActuatorFault {
    pub const fn reversed() -> Self {
        Self {
            kind: ActuatorFaultKind::Reversed,
            onset_s: 0.0,
            magnitude: 1.0,
        }
    }

    pub const fn stuck(onset_s: f64) -> Self {
        Self {
            kind: ActuatorFaultKind::Stuck,
            onset_s,
            magnitude: 0.0,
        }
    }

    pub const fn runaway(onset_s: f64, incidence_rad: f64) -> Self {
        Self {
            kind: ActuatorFaultKind::Runaway,
            onset_s,
            magnitude: incidence_rad,
        }
    }

    pub const fn gain_loss(onset_s: f64, scale: f64) -> Self {
        Self {
            kind: ActuatorFaultKind::GainLoss,
            onset_s,
            magnitude: scale,
        }
    }
}

/// Shape of a distance-triggered local vertical-wind cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WindCellKind {
    /// Downward bump (positive amplitude = sinking air).
    Downdraft,
    /// Upward bump.
    Updraft,
    /// Longitudinal vortex section: upward then downward
    /// across the cell (sign flips at the centre).
    Vortex,
}

/// A local vertical-wind cell the aircraft must pass through:
/// centred at a ground distance, so encounter is guaranteed
/// by construction rather than by trajectory luck. The
/// profile is the CS-25.341 / FAR 25.341 discrete-gust
/// 1-cosine form `w(x) = (U/2) (1 - cos(pi x / H))` over
/// the gust length `2H`: `width_m` is `2H` (H the gust
/// gradient distance) and `amplitude_mps` is the peak gust
/// velocity U (down positive for a downdraft). Only the
/// shape and the H-sweep procedure are borrowed; the
/// regulation's design gust velocities assume transport
/// aircraft and are not used.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalWindCell {
    pub kind: WindCellKind,
    pub centre_distance_m: f64,
    pub width_m: f64,
    pub amplitude_mps: f64,
}

impl LocalWindCell {
    /// 1-cosine discrete gust (CS-25.341 shape): peak
    /// `amplitude_mps` at `centre_distance_m`, gust gradient
    /// distance `gradient_distance_h_m` (full gust length
    /// `2H`). Positive amplitude is a downdraft.
    pub fn one_cosine(
        centre_distance_m: f64,
        gradient_distance_h_m: f64,
        amplitude_mps: f64,
    ) -> Self {
        Self {
            kind: if amplitude_mps >= 0.0 {
                WindCellKind::Downdraft
            } else {
                WindCellKind::Updraft
            },
            centre_distance_m,
            width_m: 2.0 * gradient_distance_h_m,
            amplitude_mps: amplitude_mps.abs(),
        }
    }

    /// Vertical wind (m/s, down positive) at a ground
    /// distance from exit.
    pub fn vertical_wind_mps(&self, distance_m: f64) -> f64 {
        if self.width_m <= 0.0 {
            return 0.0;
        }
        let u = (distance_m - self.centre_distance_m) / self.width_m;
        if !(-0.5..=0.5).contains(&u) {
            return 0.0;
        }
        let window = 0.5 * (1.0 + (std::f64::consts::TAU * u).cos());
        match self.kind {
            WindCellKind::Downdraft => self.amplitude_mps * window,
            WindCellKind::Updraft => -self.amplitude_mps * window,
            // Down on entry, up on exit: one full sine period
            // across the cell, windowed to zero at the edges.
            WindCellKind::Vortex => self.amplitude_mps * (std::f64::consts::TAU * u).sin() * window,
        }
    }
}

/// The complete fault injection for one flight. The default
/// ([`FaultSpec::NONE`]) is no fault, and every established
/// result reproduces with it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaultSpec {
    /// Up to four simultaneous sensor faults.
    pub sensor: [Option<SensorFault>; 4],
    /// Elevator actuator fault, if any.
    pub actuator: Option<ActuatorFault>,
    /// Local vertical-wind cell, if any.
    pub wind_cell: Option<LocalWindCell>,
    /// Additional airframe centre-of-mass offset (m, positive
    /// = forward) on top of the drawn error item, unknown to
    /// the controller. The composite-CG shift is 47/104 of
    /// this (airframe mass fraction), as with `--cg-offset-m`.
    pub cg_offset_m: f64,
    /// Gust sigma scale relative to the stage-3 environment
    /// (0 = the base environment unchanged, calm in the
    /// survival base). Positive values install the stage-3
    /// gust sigmas times this scale.
    pub gust_scale: f64,
    /// Wind-shear surface fraction override (1.0 = no shear
    /// override; below 1 installs that shear).
    pub shear_surface_fraction: f64,
    /// Dryden turbulence intensity W20 (m/s; 0 = off).
    /// Positive installs the MIL-F-8785C low-altitude
    /// Dryden process (u_g, w_g, q_g) in place of the OU
    /// gust process.
    pub dryden_w20_mps: f64,
    /// Exit-airspeed offset (m/s) from the scenario exit
    /// (0 = unchanged, negative = slow launch). Unknown to
    /// the controller, which is built around the nominal
    /// exit. Applied by the survival runner, not the plant.
    pub exit_airspeed_delta_mps: f64,
    /// Exit pitch (rad, nose-up positive; the velocity
    /// stays horizontal, so this is the starting angle of
    /// attack). 0 = the nominal level exit.
    pub exit_pitch_rad: f64,
    /// Headwind offset (m/s) from the scenario headwind
    /// (0 = unchanged, negative = toward a tailwind launch).
    pub headwind_delta_mps: f64,
    /// Exit pitch rate q (rad/s, nose-up positive).
    pub exit_pitch_rate_rad_s: f64,
    /// Exit heading offset (rad) from the course axis.
    pub exit_heading_rad: f64,
    /// Exit CG altitude offset (m). The division floors
    /// the absolute altitude at 10.5 m (deck geometry);
    /// positive offsets price a floated-up exit.
    pub exit_altitude_delta_m: f64,
    /// Deterministic as-built airframe-parameter mismatch
    /// (inertia tensor, mass, tail effectiveness, polar
    /// coefficients, rigging) composed on top of the drawn
    /// error items, plant-side only. The controller is
    /// built from the design values and does not know: this
    /// prices design-vs-as-built parameter error, which is
    /// ordinary manufacturing reality, not a fault event.
    /// The neutral offset leaves the plant unchanged.
    pub airframe: AircraftVariations,
}

impl Default for FaultSpec {
    fn default() -> Self {
        Self::NONE
    }
}

impl FaultSpec {
    pub const NONE: Self = Self {
        sensor: [None; 4],
        actuator: None,
        wind_cell: None,
        cg_offset_m: 0.0,
        gust_scale: 0.0,
        shear_surface_fraction: 1.0,
        dryden_w20_mps: 0.0,
        exit_airspeed_delta_mps: 0.0,
        exit_pitch_rad: 0.0,
        headwind_delta_mps: 0.0,
        exit_pitch_rate_rad_s: 0.0,
        exit_heading_rad: 0.0,
        exit_altitude_delta_m: 0.0,
        airframe: AircraftVariations {
            pilot_mass_delta_kg: 0.0,
            cg_offset_m: 0.0,
            induced_drag_scale: 1.0,
            profile_drag_scale: 1.0,
            lift_scale: 1.0,
            clmax_scale: 1.0,
            stall_alpha_offset_rad: 0.0,
            tail_incidence_offset_rad: 0.0,
            tail_effectiveness_scale: 1.0,
            pitch_inertia_scale: 1.0,
            airframe_mass_delta_kg: 0.0,
            roll_inertia_scale: 1.0,
            yaw_inertia_scale: 1.0,
            pitch_moment_scale: 1.0,
        },
    };

    /// Spec with one sensor fault.
    pub fn sensor(fault: SensorFault) -> Self {
        let mut spec = Self::NONE;
        spec.sensor[0] = Some(fault);
        spec
    }

    /// Spec with one actuator fault.
    pub fn actuator(fault: ActuatorFault) -> Self {
        Self {
            actuator: Some(fault),
            ..Self::NONE
        }
    }

    /// Adds a sensor fault in the first free slot.
    pub fn with_sensor(mut self, fault: SensorFault) -> Self {
        if let Some(slot) = self.sensor.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some(fault);
        }
        self
    }
}

/// Exposure actually received from the fault environment in
/// one flight, recorded by the runner. For a wind cell this
/// separates "tolerated it" from "never met it"; the
/// non-finite command count records how often the servo
/// driver's failsafe had to hold a channel because the
/// controller demanded a non-finite incidence (the
/// unvalidated-NaN path).
#[derive(Clone, Copy, Debug, Default)]
pub struct FaultExposure {
    /// Peak |cell vertical wind| encountered (m/s).
    pub cell_max_abs_wind_mps: f64,
    /// Time integral of |cell vertical wind| (m).
    pub cell_integral_abs_wind_m: f64,
    /// Time spent inside the cell window (s).
    pub cell_time_s: f64,
    /// Ticks where a channel demand was non-finite and the
    /// runner held the channel at its fixed value.
    pub nonfinite_command_ticks: u64,
}

/// Stateful fault injector: freeze/dropout/delay memory per
/// sensor fault slot, plus the stuck-surface memory. One per
/// flight, stepped by the runner.
pub struct FaultInjector {
    spec: FaultSpec,
    /// Last delivered channel values, per fault slot, for
    /// freeze and dropout hold. The vector layout is the
    /// channel's field tuple (see `channel_values`).
    held: [Option<[f64; 3]>; 4],
    /// Delay lines per fault slot (channel value tuples).
    delay_lines: [Vec<[f64; 3]>; 4],
    /// Applied elevator incidence captured at a stuck onset.
    stuck_elevator_rad: Option<f64>,
    rng: Rng,
}

impl FaultInjector {
    pub fn new(spec: FaultSpec, seed: u64) -> Self {
        Self {
            spec,
            held: [None; 4],
            delay_lines: Default::default(),
            stuck_elevator_rad: None,
            // Disjoint stream: fault randomness (dropout,
            // added noise) must not shift the established
            // sensor/gust noise sequences.
            rng: Rng::new(seed ^ 0xFA07_17EC),
        }
    }

    /// Applies the sensor faults to one raw frame at time
    /// `t_s`. Faults apply in slot order, so a composite
    /// spec can stack e.g. added noise under a later freeze.
    pub fn apply_sensor_faults(
        &mut self,
        mut frame: SensorFrame,
        t_s: f64,
        dt_s: f64,
    ) -> SensorFrame {
        for (index, fault) in self.spec.sensor.iter().enumerate() {
            let Some(fault) = fault else { continue };
            if t_s < fault.onset_s {
                // Track the pre-onset value so freeze/dropout
                // hold the last healthy sample.
                self.held[index] = Some(channel_values(&frame, fault.channel));
                continue;
            }
            let values = channel_values(&frame, fault.channel);
            let corrupted = match fault.kind {
                SensorFaultKind::Unavailable | SensorFaultKind::StuckNan => [f64::NAN; 3],
                SensorFaultKind::StuckZero => [0.0; 3],
                SensorFaultKind::StuckMax => stuck_max_values(fault.channel),
                SensorFaultKind::Freeze => *self.held[index].get_or_insert(values),
                SensorFaultKind::Dropout => {
                    if self.rng.uniform() < fault.magnitude {
                        *self.held[index].get_or_insert(values)
                    } else {
                        self.held[index] = Some(values);
                        values
                    }
                }
                SensorFaultKind::AddedNoise => {
                    let sigma = nominal_noise_sigma(fault.channel);
                    std::array::from_fn(|i| {
                        values[i] + fault.magnitude * sigma[i] * self.rng.gaussian()
                    })
                }
                SensorFaultKind::Bias | SensorFaultKind::AttitudeBias => std::array::from_fn(|i| {
                    values[i] + fault.magnitude * bias_scale(fault.channel, fault.kind, i)
                }),
                SensorFaultKind::AddedDelay => {
                    let line = &mut self.delay_lines[index];
                    line.push(values);
                    let delay_ticks = (fault.magnitude / dt_s).round() as usize;
                    if line.len() > delay_ticks {
                        line[line.len() - 1 - delay_ticks]
                    } else {
                        line[0]
                    }
                }
            };
            if fault.kind != SensorFaultKind::Freeze && fault.kind != SensorFaultKind::Dropout {
                self.held[index] = Some(corrupted);
            }
            set_channel_values(&mut frame, fault.channel, corrupted);
        }
        frame
    }

    /// Transforms the elevator demand (rad) through the
    /// actuator fault before the servo: reversed wiring and
    /// gain loss act on the demand. The stuck fault acts on
    /// the applied incidence instead (see
    /// [`Self::apply_stuck`]).
    pub fn transform_elevator_demand(&self, demand_rad: f64, t_s: f64) -> f64 {
        match self.spec.actuator {
            Some(ActuatorFault {
                kind: ActuatorFaultKind::Reversed,
                ..
            }) => -demand_rad,
            Some(ActuatorFault {
                kind: ActuatorFaultKind::GainLoss,
                onset_s,
                magnitude,
            }) if t_s >= onset_s => demand_rad * magnitude,
            Some(ActuatorFault {
                kind: ActuatorFaultKind::Runaway,
                onset_s,
                magnitude,
            }) if t_s >= onset_s => magnitude,
            _ => demand_rad,
        }
    }

    /// Applies the stuck-surface fault to the applied
    /// elevator incidence: from the onset the surface holds
    /// the incidence it had when it jammed.
    pub fn apply_stuck(&mut self, applied_rad: f64, t_s: f64) -> f64 {
        match self.spec.actuator {
            Some(ActuatorFault {
                kind: ActuatorFaultKind::Stuck,
                onset_s,
                ..
            }) if t_s >= onset_s => *self.stuck_elevator_rad.get_or_insert(applied_rad),
            _ => applied_rad,
        }
    }
}

/// The frame fields a channel owns, as a fixed tuple. Pitot:
/// (airspeed, headwind, unused). Altimeter: (altitude,
/// unused, unused). IMU: (pitch rate, pitch, specific
/// force). The headwind estimate rides with the pitot
/// because it is derived from pitot minus GNSS ground speed.
fn channel_values(frame: &SensorFrame, channel: SensorChannel) -> [f64; 3] {
    match channel {
        SensorChannel::Pitot => [frame.airspeed_mps, frame.headwind_mps, 0.0],
        SensorChannel::Altimeter => [frame.altitude_m, 0.0, 0.0],
        SensorChannel::Imu => [
            frame.pitch_rate_rad_s,
            frame.pitch_rad,
            frame.specific_force_down_mps2,
        ],
    }
}

fn set_channel_values(frame: &mut SensorFrame, channel: SensorChannel, values: [f64; 3]) {
    match channel {
        SensorChannel::Pitot => {
            frame.airspeed_mps = values[0];
            frame.headwind_mps = values[1];
        }
        SensorChannel::Altimeter => frame.altitude_m = values[0],
        SensorChannel::Imu => {
            frame.pitch_rate_rad_s = values[0];
            frame.pitch_rad = values[1];
            frame.specific_force_down_mps2 = values[2];
        }
    }
}

/// Raw-register maximum per channel: the altimeter reports
/// the `2^32 - 1` count, the pitot its 16-bit full scale,
/// the IMU its gyro/attitude/accelerometer full scales.
fn stuck_max_values(channel: SensorChannel) -> [f64; 3] {
    match channel {
        SensorChannel::Pitot => [65.535, 65.535, 0.0],
        SensorChannel::Altimeter => [4_294_967_295.0, 0.0, 0.0],
        SensorChannel::Imu => [34.907, std::f64::consts::PI, 156.96],
    }
}

/// Which tuple fields a bias fault offsets: the primary
/// quantity of each channel (pitot airspeed and its derived
/// headwind together, altimeter altitude, IMU pitch rate),
/// or the IMU pitch attitude for `AttitudeBias`.
fn bias_scale(channel: SensorChannel, kind: SensorFaultKind, index: usize) -> f64 {
    match (channel, kind, index) {
        (SensorChannel::Pitot, SensorFaultKind::Bias, 0 | 1) => 1.0,
        (SensorChannel::Altimeter, SensorFaultKind::Bias, 0) => 1.0,
        (SensorChannel::Imu, SensorFaultKind::Bias, 0) => 1.0,
        (SensorChannel::Imu, SensorFaultKind::AttitudeBias, 1) => 1.0,
        _ => 0.0,
    }
}

/// Nominal 1-sigma noise per channel field (the stage-2
/// sensor values), the unit of the added-noise magnitude.
fn nominal_noise_sigma(channel: SensorChannel) -> [f64; 3] {
    match channel {
        SensorChannel::Pitot => [0.08, 0.10, 0.0],
        SensorChannel::Altimeter => [0.03, 0.0, 0.0],
        SensorChannel::Imu => [0.005, 0.002, 0.15],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> SensorFrame {
        SensorFrame {
            pitch_rate_rad_s: 0.01,
            pitch_rad: 0.02,
            airspeed_mps: 9.0,
            altitude_m: 8.0,
            headwind_mps: 1.0,
            specific_force_down_mps2: -9.8,
            heading_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            pilot_position_m: None,
        }
    }

    #[test]
    fn freeze_holds_last_pre_onset_value() {
        let spec = FaultSpec::sensor(SensorFault::new(
            SensorChannel::Altimeter,
            SensorFaultKind::Freeze,
            1.0,
        ));
        let mut injector = FaultInjector::new(spec, 1);
        let before = injector.apply_sensor_faults(frame(), 0.5, 0.01);
        assert_eq!(before.altitude_m, 8.0);
        let mut later = frame();
        later.altitude_m = 3.0;
        let after = injector.apply_sensor_faults(later, 1.5, 0.01);
        assert_eq!(after.altitude_m, 8.0, "frozen at pre-onset value");
        // Other channels pass through.
        assert_eq!(after.airspeed_mps, 9.0);
    }

    #[test]
    fn freeze_at_zero_onset_holds_first_value() {
        // Regression: freeze@0s used to pass every live
        // value through (held value never initialised),
        // making the level fault-free.
        let spec = FaultSpec::sensor(SensorFault::new(
            SensorChannel::Imu,
            SensorFaultKind::Freeze,
            0.0,
        ));
        let mut injector = FaultInjector::new(spec, 1);
        let first = injector.apply_sensor_faults(frame(), 0.0, 0.01);
        let mut later = frame();
        later.pitch_rate_rad_s = 0.5;
        later.pitch_rad = 0.4;
        let after = injector.apply_sensor_faults(later, 1.0, 0.01);
        assert_eq!(after.pitch_rate_rad_s, first.pitch_rate_rad_s);
        assert_eq!(after.pitch_rad, first.pitch_rad);
    }

    #[test]
    fn stuck_and_nan_values_reach_the_frame() {
        let spec = FaultSpec::sensor(SensorFault::new(
            SensorChannel::Altimeter,
            SensorFaultKind::StuckMax,
            0.0,
        ))
        .with_sensor(SensorFault::new(
            SensorChannel::Pitot,
            SensorFaultKind::StuckNan,
            0.0,
        ));
        let mut injector = FaultInjector::new(spec, 1);
        let corrupted = injector.apply_sensor_faults(frame(), 0.0, 0.01);
        assert_eq!(corrupted.altitude_m, 4_294_967_295.0);
        assert!(corrupted.airspeed_mps.is_nan());
        assert!(corrupted.headwind_mps.is_nan());
    }

    #[test]
    fn imu_bias_kinds_offset_rate_and_attitude_separately() {
        let spec = FaultSpec::sensor(
            SensorFault::new(SensorChannel::Imu, SensorFaultKind::Bias, 0.0).with_magnitude(0.03),
        )
        .with_sensor(
            SensorFault::new(SensorChannel::Imu, SensorFaultKind::AttitudeBias, 0.0)
                .with_magnitude(-0.05),
        );
        let mut injector = FaultInjector::new(spec, 1);
        let corrupted = injector.apply_sensor_faults(frame(), 0.0, 0.01);
        assert!((corrupted.pitch_rate_rad_s - 0.04).abs() < 1e-12);
        assert!((corrupted.pitch_rad - (-0.03)).abs() < 1e-12);
        // Specific force and other channels pass through.
        assert_eq!(corrupted.specific_force_down_mps2, -9.8);
        assert_eq!(corrupted.airspeed_mps, 9.0);
    }

    #[test]
    fn reversed_and_gain_loss_transform_the_demand() {
        let reversed = FaultInjector::new(FaultSpec::actuator(ActuatorFault::reversed()), 1);
        assert_eq!(reversed.transform_elevator_demand(0.05, 0.0), -0.05);
        let gain = FaultInjector::new(FaultSpec::actuator(ActuatorFault::gain_loss(2.0, 0.3)), 1);
        assert_eq!(gain.transform_elevator_demand(0.1, 1.0), 0.1);
        assert!((gain.transform_elevator_demand(0.1, 3.0) - 0.03).abs() < 1e-12);
    }

    #[test]
    fn stuck_surface_holds_onset_incidence() {
        let mut injector = FaultInjector::new(FaultSpec::actuator(ActuatorFault::stuck(1.0)), 1);
        assert_eq!(injector.apply_stuck(0.02, 0.5), 0.02);
        assert_eq!(injector.apply_stuck(0.03, 1.0), 0.03);
        assert_eq!(injector.apply_stuck(-0.05, 2.0), 0.03);
    }

    #[test]
    fn wind_cell_is_distance_triggered_and_bounded() {
        let cell = LocalWindCell {
            kind: WindCellKind::Downdraft,
            centre_distance_m: 100.0,
            width_m: 40.0,
            amplitude_mps: 2.0,
        };
        assert_eq!(cell.vertical_wind_mps(50.0), 0.0);
        assert!((cell.vertical_wind_mps(100.0) - 2.0).abs() < 1e-12);
        assert_eq!(cell.vertical_wind_mps(150.0), 0.0);
        let vortex = LocalWindCell {
            kind: WindCellKind::Vortex,
            ..cell
        };
        assert!(vortex.vertical_wind_mps(90.0) < 0.0, "updraft on entry");
        assert!(vortex.vertical_wind_mps(110.0) > 0.0, "downdraft on exit");
        assert_eq!(vortex.vertical_wind_mps(100.0), 0.0);
    }
}
