//! Construction of the bundled REWRITE aircraft from the physics crate's
//! public API only.
//!
//! The physics crate ships no aircraft data: its `test_aircraft` fixture is
//! `#[cfg(test)]` inside the crate and cannot be used by downstream crates.
//! The analyzer therefore rebuilds the simulator's bundled aircraft
//! (`bpg042-playable-hybrid-rewrite`, model_version 9) from the transcribed
//! document values in [`crate::aircraft::data`], following the same
//! preparation the game performs (strip partition by `strip_fractions`,
//! per-strip frames from the quarter-chord line direction, whole-aircraft
//! static polar plus per-surface strip increments).

pub mod data;

use birdman_sim_physics::{
    AircraftModel, BodyPoint, BodyVector, ElementOrientation, ElementReference, Gravity,
    HybridAnchor, HybridModel, HybridProxy, HybridSection, HybridSurface, HybridSurfaceGeometry,
    HybridSurfaceRole, InertiaTensor, PolarAnalysisMethod, PolarMomentAxes, StaticPolar,
    StaticPolarCoefficients, StaticPolarMetadata, StaticPolarRow, SteadyGlideConditions,
    SteadyGlideTrim, TailActuatorLimits, TailAerodynamics,
};

use crate::aircraft::data::{
    FIN_LIFT_ANCHOR, FIN_MIRROR_SPAN, FIN_SECTIONS, FIN_STRIP_FRACTIONS, FIN_TAIL_CD0, FIN_TAIL_CM,
    FIN_TAIL_EFFICIENCY, POLAR_ROWS, SectionRow, TAIL_LIFT_ANCHOR, TAIL_MIRROR_SPAN, TAIL_SECTIONS,
    TAIL_STRIP_FRACTIONS, TAIL_TAIL_CD0, TAIL_TAIL_CM, TAIL_TAIL_EFFICIENCY, WING_LIFT_ANCHOR,
    WING_MIRROR_SPAN, WING_SECTIONS, WING_STRIP_FRACTIONS,
};

/// Air density of the aircraft document's trim block (kg/m^3). The physics
/// load evaluation uses this density, as does the game.
pub const AIR_DENSITY_KG_M3: f64 = 1.15;
/// Standard gravity used by the aircraft document (m/s^2).
pub const GRAVITY_MPS2: f64 = 9.80665;
/// Document trim airspeed (m/s).
pub const TRIM_AIRSPEED_MPS: f64 = 10.6;
/// Configuration identifier of the transcribed document.
pub const CONFIGURATION_ID: &str = "bpg042-playable-hybrid-rewrite";
/// Model version of the transcribed document.
pub const MODEL_VERSION: u32 = 9;
/// Stall-break angle of attack (rad): the polar knot where lift peaks
/// (CLMAX 1.7) in [`crate::aircraft::data::POLAR_ROWS`]. This exact knot
/// value is the single source; rounded copies (0.149218, 0.14922) must
/// not be reintroduced elsewhere.
pub const STALL_ALPHA_RAD: f64 = 0.14921760787408836;
/// Composite-CG altitude at water contact (m): the deepest contact
/// station underside sits this far below the datum (see
/// [`contact_points`]), matching the game's contact datum height.
pub const CONTACT_ALTITUDE_M: f64 = 1.32;
/// Pilot longitudinal travel limit (m, symmetric): the physical
/// travel the mass model is built with. Controller command clamps
/// sit inside this.
pub const PILOT_TRAVEL_LIMIT_M: f64 = 0.4;

/// Owned storage for the rebuilt aircraft: mass model plus every borrowed
/// section, strip and polar row the hybrid model references.
pub struct RewriteAircraft {
    aircraft: AircraftModel,
    wing_sections: Vec<HybridSection>,
    tail_sections: Vec<HybridSection>,
    fin_sections: Vec<HybridSection>,
    wing_proxies: Vec<HybridProxy>,
    tail_proxies: Vec<HybridProxy>,
    fin_proxies: Vec<HybridProxy>,
    rows: Vec<StaticPolarRow>,
    tail_effectiveness_scale: f64,
}

struct SurfaceSpec {
    role: HybridSurfaceRole,
    sections: &'static [SectionRow],
    strip_fractions: &'static [f64],
    lift_anchor: [f64; 2],
    mirror_span: bool,
    tail_aerodynamics: Option<TailAerodynamics>,
}

fn surface_specs(tail_effectiveness_scale: f64) -> [SurfaceSpec; 3] {
    [
        SurfaceSpec {
            role: HybridSurfaceRole::MainWing,
            sections: WING_SECTIONS,
            strip_fractions: WING_STRIP_FRACTIONS,
            lift_anchor: WING_LIFT_ANCHOR,
            mirror_span: WING_MIRROR_SPAN,
            tail_aerodynamics: None,
        },
        SurfaceSpec {
            role: HybridSurfaceRole::HorizontalTail,
            sections: TAIL_SECTIONS,
            strip_fractions: TAIL_STRIP_FRACTIONS,
            lift_anchor: TAIL_LIFT_ANCHOR,
            mirror_span: TAIL_MIRROR_SPAN,
            tail_aerodynamics: Some(
                TailAerodynamics::try_new(
                    TAIL_TAIL_CD0,
                    TAIL_TAIL_EFFICIENCY * tail_effectiveness_scale,
                    TAIL_TAIL_CM,
                )
                .expect("document tail aerodynamics are valid"),
            ),
        },
        SurfaceSpec {
            role: HybridSurfaceRole::VerticalTail,
            sections: FIN_SECTIONS,
            strip_fractions: FIN_STRIP_FRACTIONS,
            lift_anchor: FIN_LIFT_ANCHOR,
            mirror_span: FIN_MIRROR_SPAN,
            tail_aerodynamics: Some(
                TailAerodynamics::try_new(FIN_TAIL_CD0, FIN_TAIL_EFFICIENCY, FIN_TAIL_CM)
                    .expect("document fin aerodynamics are valid"),
            ),
        },
    ]
}

fn build_sections(rows: &[SectionRow]) -> Vec<HybridSection> {
    rows.iter()
        .map(|row| {
            let [x, y, z] = row.quarter_chord_frd_m;
            HybridSection::try_new(
                BodyPoint::try_new(x, y, z).expect("document section point is finite"),
                row.chord_m,
            )
            .expect("document section is valid")
        })
        .collect()
}

/// Mirrors the game's strip partition: each consecutive section pair is cut
/// at every strip fraction landing strictly inside the pair's span interval,
/// and each strip frame follows the pair's quarter-chord line direction.
/// The document carries zero twist on every section, so the game's twist
/// rotation is the identity here.
fn build_proxies(
    geometry: HybridSurfaceGeometry<'_>,
    sections: &[HybridSection],
    strip_fractions: &[f64],
    anchor: HybridAnchor,
    vertical: bool,
) -> Vec<HybridProxy> {
    let axis = if vertical { 2 } else { 1 };
    let first_span = sections[0].quarter_chord().components()[axis];
    let last_span = sections[sections.len() - 1].quarter_chord().components()[axis];
    let span = last_span - first_span;
    let mut proxies = Vec::new();
    for pair in sections.windows(2) {
        let first = pair[0].quarter_chord().components();
        let second = pair[1].quarter_chord().components();
        let direction_y = second[1] - first[1];
        let direction_z = second[2] - first[2];
        let length = direction_y.hypot(direction_z);
        let orientation = ElementOrientation::try_new(
            BodyVector::try_new(1.0, 0.0, 0.0).expect("unit axis"),
            BodyVector::try_new(0.0, direction_y / length, direction_z / length)
                .expect("strip direction is finite"),
            BodyVector::try_new(0.0, -direction_z / length, direction_y / length)
                .expect("strip direction is finite"),
        )
        .expect("strip frame is orthonormal");
        let mut start = first[axis];
        for end in strip_fractions
            .iter()
            .map(|fraction| match *fraction {
                0.0 => first_span,
                1.0 => last_span,
                fraction => first_span + span * fraction,
            })
            .filter(|boundary| *boundary > first[axis] && *boundary < second[axis])
            .chain(core::iter::once(second[axis]))
        {
            proxies.push(
                HybridProxy::try_new(geometry, [start, end], orientation, anchor)
                    .expect("document strip partition is valid"),
            );
            start = end;
        }
    }
    proxies
}

impl RewriteAircraft {
    /// Builds the mass model and all aerodynamic storage from the document.
    pub fn new() -> Self {
        Self::with_variations(&crate::sim::realworld::AircraftVariations::default())
    }

    /// Builds the aircraft with real-world uncertainty variations:
    /// pilot mass offset, airframe centre-of-mass offset and polar
    /// reference span scale (ground-effect strength). The default
    /// variations reproduce the document aircraft exactly.
    pub fn with_variations(variations: &crate::sim::realworld::AircraftVariations) -> Self {
        let aircraft = AircraftModel::try_new(
            47.0 + variations.airframe_mass_delta_kg,
            InertiaTensor::diagonal(
                993.02176 * variations.roll_inertia_scale,
                50.7894 * variations.pitch_inertia_scale,
                1028.25364 * variations.yaw_inertia_scale,
            )
            .expect("document inertia is valid"),
            57.0 + variations.pilot_mass_delta_kg,
            0.0,
            -PILOT_TRAVEL_LIMIT_M,
            PILOT_TRAVEL_LIMIT_M,
            0.3,
            0.8,
            [variations.cg_offset_m, 0.0, 0.0],
            [
                TailActuatorLimits::try_new([-0.2, 0.2], 1.0)
                    .expect("document elevator limits are valid"),
                TailActuatorLimits::try_new([-0.2617993877991494, 0.2617993877991494], 1.0)
                    .expect("document rudder limits are valid"),
            ],
        )
        .expect("document mass model is valid");

        let specs = surface_specs(variations.tail_effectiveness_scale);
        let mut sections = [
            build_sections(specs[0].sections),
            build_sections(specs[1].sections),
            build_sections(specs[2].sections),
        ];
        let mut proxies: [Vec<HybridProxy>; 3] = [Vec::new(), Vec::new(), Vec::new()];
        for (index, spec) in specs.iter().enumerate() {
            let geometry = HybridSurfaceGeometry::try_new(
                spec.role,
                &sections[index],
                if spec.mirror_span {
                    birdman_sim_physics::PlanformSymmetry::MirrorSpan
                } else {
                    birdman_sim_physics::PlanformSymmetry::Unrestricted
                },
            )
            .expect("document surface geometry is valid");
            let anchor = HybridAnchor::try_new(spec.lift_anchor[0], spec.lift_anchor[1])
                .expect("document lift anchor is valid");
            proxies[index] = build_proxies(
                geometry,
                &sections[index],
                spec.strip_fractions,
                anchor,
                spec.role == HybridSurfaceRole::VerticalTail,
            );
        }
        let (wing_sections, tail_sections, fin_sections) = (
            std::mem::take(&mut sections[0]),
            std::mem::take(&mut sections[1]),
            std::mem::take(&mut sections[2]),
        );
        let rows = POLAR_ROWS
            .iter()
            .map(|row| {
                // Stall break and CLmax are separate
                // parameters: pre-stall lift scales with
                // `lift_scale`, the stall knot and post-stall
                // lift with `clmax_scale`, and the knot/post-
                // stall alphas shift by
                // `stall_alpha_offset_rad`.
                let at_or_beyond_stall = row.alpha_rad >= STALL_ALPHA_RAD - 1e-12;
                let alpha_rad = if at_or_beyond_stall {
                    row.alpha_rad + variations.stall_alpha_offset_rad
                } else {
                    row.alpha_rad
                };
                let lift_scale = if at_or_beyond_stall {
                    variations.clmax_scale
                } else {
                    variations.lift_scale
                };
                StaticPolarRow::try_new(
                    alpha_rad,
                    StaticPolarCoefficients::try_new(
                        row.lift * lift_scale,
                        row.induced_drag * variations.induced_drag_scale,
                        row.profile_drag * variations.profile_drag_scale,
                        row.side_force,
                        row.roll_moment,
                        row.pitch_moment * variations.pitch_moment_scale,
                        row.yaw_moment,
                    )
                    .expect("document polar row is valid"),
                )
                .expect("document polar row is valid")
            })
            .collect();
        Self {
            aircraft,
            wing_sections,
            tail_sections,
            fin_sections,
            wing_proxies: std::mem::take(&mut proxies[0]),
            tail_proxies: std::mem::take(&mut proxies[1]),
            fin_proxies: std::mem::take(&mut proxies[2]),
            rows,
            tail_effectiveness_scale: variations.tail_effectiveness_scale,
        }
    }

    /// Returns the validated mass and pilot model.
    pub fn aircraft(&self) -> AircraftModel {
        self.aircraft
    }

    /// Borrows the three prepared surfaces in canonical order.
    pub fn surfaces(&self) -> [HybridSurface<'_>; 3] {
        let specs = surface_specs(self.tail_effectiveness_scale);
        let storages: [(&Vec<HybridSection>, &Vec<HybridProxy>); 3] = [
            (&self.wing_sections, &self.wing_proxies),
            (&self.tail_sections, &self.tail_proxies),
            (&self.fin_sections, &self.fin_proxies),
        ];
        std::array::from_fn(|index| {
            let (sections, proxies) = storages[index];
            let geometry = HybridSurfaceGeometry::try_new(
                specs[index].role,
                sections,
                if specs[index].mirror_span {
                    birdman_sim_physics::PlanformSymmetry::MirrorSpan
                } else {
                    birdman_sim_physics::PlanformSymmetry::Unrestricted
                },
            )
            .expect("document surface geometry is valid");
            HybridSurface::try_new(geometry, proxies, specs[index].tail_aerodynamics)
                .expect("document surface is valid")
        })
    }

    /// Borrows the whole-aircraft static polar with geometry-derived
    /// reference dimensions, exactly as the game prepares it.
    pub fn polar(&self) -> StaticPolar<'_> {
        let wing = HybridSurfaceGeometry::try_new(
            HybridSurfaceRole::MainWing,
            &self.wing_sections,
            birdman_sim_physics::PlanformSymmetry::MirrorSpan,
        )
        .expect("document wing geometry is valid");
        StaticPolar::try_new(
            &self.rows,
            ElementReference::try_new(
                wing.projected_area_m2(),
                wing.projected_span_m(),
                wing.projected_mac_m(),
            )
            .expect("document reference dimensions are valid"),
            BodyPoint::origin(),
            PolarMomentAxes::WindAtBetaZero,
            StaticPolarMetadata::try_new(
                PolarAnalysisMethod::LiftingLine,
                CONFIGURATION_ID,
                MODEL_VERSION,
            )
            .expect("document polar metadata is valid"),
        )
        .expect("document polar is valid")
    }

    /// Builds the validated hybrid model borrowing this storage.
    pub fn model<'a>(&'a self, surfaces: &'a [HybridSurface<'a>; 3]) -> HybridModel<'a> {
        HybridModel::try_new(self.polar(), surfaces).expect("document hybrid model is valid")
    }

    /// Solves the steady-glide trim at one airspeed in free air at the
    /// document density, through the physics crate's generic solver.
    pub fn trim_at(&self, airspeed_mps: f64) -> SteadyGlideTrim {
        self.try_trim_at(airspeed_mps)
            .expect("document aircraft trims at the requested airspeed")
    }

    /// Attempts the trim solve, returning `None` when no steady glide
    /// exists at the requested airspeed. The solver brackets the resultant
    /// force residual over the alpha interval; near the stall the resultant
    /// peaks inside the interval and the wide bracket fails, so a second
    /// attempt caps the interval at the polar's stall knot
    /// ([`STALL_ALPHA_RAD`], CLMAX 1.7) and finds the pre-stall root.
    pub fn try_trim_at(&self, airspeed_mps: f64) -> Option<SteadyGlideTrim> {
        for upper in [0.20, STALL_ALPHA_RAD] {
            let conditions = SteadyGlideConditions::try_new(
                airspeed_mps,
                AIR_DENSITY_KG_M3,
                Gravity::try_new(GRAVITY_MPS2).expect("standard gravity is valid"),
                [-0.05, upper],
                birdman_sim_physics::GroundEffect::FREE_AIR,
            )
            .expect("trim conditions are valid");
            if let Ok(trim) = SteadyGlideTrim::try_new(self.aircraft, self.polar(), conditions) {
                return Some(trim);
            }
        }
        None
    }
}

/// Cached nominal-aircraft trim solve. The nominal trim is a
/// pure function of airspeed (design aircraft, document
/// density), but every Monte Carlo / survival trial rebuilt
/// the nominal aircraft and re-solved the same handful of
/// trim speeds (trim table, target, exit). The cache is
/// keyed by the exact airspeed bits and returns the identical
/// `SteadyGlideTrim` value, so results are bit-identical;
/// only the repeated setup cost is removed. Variations-
/// applied aircraft must use `try_trim_at` directly.
pub fn nominal_try_trim_at(airspeed_mps: f64) -> Option<SteadyGlideTrim> {
    use std::collections::HashMap;
    use std::sync::{Mutex, OnceLock};
    static CACHE: OnceLock<Mutex<HashMap<u64, Option<SteadyGlideTrim>>>> = OnceLock::new();
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let key = airspeed_mps.to_bits();
    if let Some(trim) = cache.lock().expect("trim cache").get(&key) {
        return *trim;
    }
    let trim = RewriteAircraft::new().try_trim_at(airspeed_mps);
    cache.lock().expect("trim cache").insert(key, trim);
    trim
}

/// Cached nominal trim, panicking like [`RewriteAircraft::trim_at`]
/// when no steady glide exists at the requested airspeed.
pub fn nominal_trim_at(airspeed_mps: f64) -> SteadyGlideTrim {
    nominal_try_trim_at(airspeed_mps).expect("document aircraft trims at the requested airspeed")
}

/// Body-FRD support points for water-contact detection.
///
/// The game derives its contact samples from the full structural shape; the
/// analyzer approximates them with the document's cockpit station undersides
/// (the lowest points, 1.32 m below the datum at the deepest station, which
/// matches the game's contact datum height), the main-beam endpoints, and
/// the wing and tail extremities. Documented approximation: bending
/// deformation is not applied.
pub fn contact_points() -> Vec<BodyPoint> {
    // (forward_m, center_down_m, half_height_m) cockpit stations.
    const STATIONS: [(f64, f64, f64); 10] = [
        (1.1, 1.08, 0.035),
        (1.02, 1.07, 0.1),
        (0.9, 1.06, 0.17),
        (0.75, 1.06, 0.22),
        (0.53, 1.05, 0.25),
        (0.31, 1.05, 0.27),
        (0.06, 1.04, 0.28),
        (-0.3, 1.03, 0.26),
        (-0.77, 0.98, 0.17),
        (-1.22, 0.87, 0.04),
    ];
    let mut points: Vec<BodyPoint> = STATIONS
        .iter()
        .map(|&(forward, center_down, half_height)| {
            BodyPoint::try_new(forward, 0.0, center_down + half_height)
                .expect("station point is finite")
        })
        .collect();
    for point in [
        [0.1375, 0.0, 0.73 + 0.075],            // main beam forward end + radius
        [-4.75, 0.0, 0.57 + 0.075],             // main beam aft end + radius
        [-0.38355881372621187, -12.4535, 0.36], // left wing tip underside
        [-0.38355881372621187, 12.4535, 0.36],  // right wing tip underside
        [-2.9, -1.68, 0.132],                   // horizontal tail left tip
        [-2.9, 1.68, 0.132],                    // horizontal tail right tip
        [-3.5, 0.0, 0.075],                     // vertical tail lower end
    ] {
        points.push(BodyPoint::try_new(point[0], point[1], point[2]).expect("point is finite"));
    }
    points
}
