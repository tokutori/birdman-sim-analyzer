//! Bundled REWRITE aircraft data tables for the analyzer.
//!
//! Generated from `pr-simulator-game-1` `assets/aircraft/playable-glider-v7.json`
//! (`configuration_id` `bpg042-playable-hybrid-rewrite`, `model_version` 9), the
//! simulator's own bundled aircraft document. The physics crate ships no aircraft
//! data, so the analyzer transcribes the document values here; the derivation of
//! every value from TORICA REWRITE published design data is recorded in the game
//! repository's derivation notes. Regenerate by re-running the transcription
//! against a newer bundled document and reviewing the diff.

/// One lifting-surface section: quarter-chord point (body FRD, m) and chord (m).
pub struct SectionRow {
    pub quarter_chord_frd_m: [f64; 3],
    pub chord_m: f64,
}

/// One whole-aircraft static polar row.
pub struct PolarRow {
    pub alpha_rad: f64,
    pub lift: f64,
    pub induced_drag: f64,
    pub profile_drag: f64,
    pub side_force: f64,
    pub roll_moment: f64,
    pub pitch_moment: f64,
    pub yaw_moment: f64,
}

pub const WING_SECTIONS: &[SectionRow] = &[
    SectionRow {
        quarter_chord_frd_m: [-0.38355881372621187, -12.4535, 0.33599999999999997],
        chord_m: 0.39662966484992773,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.35099263786832363, -11.67515625, 0.4139999999999999],
        chord_m: 0.4418586413303491,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.31842646201043534, -10.8968125, 0.49200000000000005],
        chord_m: 0.4870876178107705,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.2858602861525471, -10.11846875, 0.57],
        chord_m: 0.5323165942911919,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.25329411029465887, -9.340125, 0.6026666666666667],
        chord_m: 0.5775455707716134,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.22072793443677058, -8.56178125, 0.6353333333333334],
        chord_m: 0.6227745472520348,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.1881617585788824, -7.7834375, 0.668],
        chord_m: 0.6680035237324562,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.15559558272099416, -7.00509375, 0.6742],
        chord_m: 0.7132325002128777,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.12302940686310593, -6.22675, 0.6804],
        chord_m: 0.758461476693299,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.09046323100521766, -5.44840625, 0.6866],
        chord_m: 0.8036904531737203,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.05789705514732943, -4.6700625, 0.6928],
        chord_m: 0.8489194296541418,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.02533087928944122, -3.891718750000001, 0.699],
        chord_m: 0.8941484061345633,
    },
    SectionRow {
        quarter_chord_frd_m: [0.007235296568447069, -3.1133749999999996, 0.7052],
        chord_m: 0.9393773826149847,
    },
    SectionRow {
        quarter_chord_frd_m: [0.03980147242633529, -2.33503125, 0.7114],
        chord_m: 0.9846063590954061,
    },
    SectionRow {
        quarter_chord_frd_m: [0.0723676482842235, -1.5566875000000007, 0.7176],
        chord_m: 1.0298353355758274,
    },
    SectionRow {
        quarter_chord_frd_m: [0.1049338241421118, -0.7783437499999994, 0.7238],
        chord_m: 1.0750643120562489,
    },
    SectionRow {
        quarter_chord_frd_m: [0.1375, 0.0, 0.73],
        chord_m: 1.1202932885366703,
    },
    SectionRow {
        quarter_chord_frd_m: [0.1049338241421118, 0.7783437499999994, 0.7238],
        chord_m: 1.0750643120562489,
    },
    SectionRow {
        quarter_chord_frd_m: [0.0723676482842235, 1.5566875000000007, 0.7176],
        chord_m: 1.0298353355758274,
    },
    SectionRow {
        quarter_chord_frd_m: [0.03980147242633529, 2.33503125, 0.7114],
        chord_m: 0.9846063590954061,
    },
    SectionRow {
        quarter_chord_frd_m: [0.007235296568447069, 3.1133749999999996, 0.7052],
        chord_m: 0.9393773826149847,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.02533087928944122, 3.891718750000001, 0.699],
        chord_m: 0.8941484061345633,
    },
    SectionRow {
        quarter_chord_frd_m: [
            -0.057897055147329374,
            4.6700624999999985,
            0.6928000000000001,
        ],
        chord_m: 0.8489194296541419,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.09046323100521766, 5.44840625, 0.6866],
        chord_m: 0.8036904531737203,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.12302940686310593, 6.226750000000001, 0.6804],
        chord_m: 0.758461476693299,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.1555955827209941, 7.005093749999999, 0.6742],
        chord_m: 0.7132325002128778,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.1881617585788824, 7.7834375, 0.668],
        chord_m: 0.6680035237324562,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.2207279344367707, 8.561781250000001, 0.6353333333333333],
        chord_m: 0.6227745472520347,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.2532941102946588, 9.340124999999999, 0.6026666666666667],
        chord_m: 0.5775455707716135,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.2858602861525471, 10.11846875, 0.57],
        chord_m: 0.5323165942911919,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.3184264620104354, 10.896812500000001, 0.4919999999999999],
        chord_m: 0.4870876178107705,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.3509926378683235, 11.675156249999999, 0.41400000000000015],
        chord_m: 0.4418586413303492,
    },
    SectionRow {
        quarter_chord_frd_m: [-0.38355881372621187, 12.4535, 0.33599999999999997],
        chord_m: 0.39662966484992773,
    },
];
pub const WING_STRIP_FRACTIONS: &[f64] = &[
    0.0, 0.03125, 0.0625, 0.09375, 0.125, 0.15625, 0.1875, 0.21875, 0.25, 0.28125, 0.3125, 0.34375,
    0.375, 0.40625, 0.4375, 0.46875, 0.5, 0.53125, 0.5625, 0.59375, 0.625, 0.65625, 0.6875,
    0.71875, 0.75, 0.78125, 0.8125, 0.84375, 0.875, 0.90625, 0.9375, 0.96875, 1.0,
];
pub const WING_LIFT_ANCHOR: [f64; 2] = [0.7963822004382896, 0.0];
pub const WING_MIRROR_SPAN: bool = true;

pub const TAIL_SECTIONS: &[SectionRow] = &[
    SectionRow {
        quarter_chord_frd_m: [-2.9, -1.68, 0.1],
        chord_m: 0.5394636797619048,
    },
    SectionRow {
        quarter_chord_frd_m: [-2.9, 1.68, 0.1],
        chord_m: 0.5394636797619048,
    },
];
pub const TAIL_STRIP_FRACTIONS: &[f64] = &[0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0];
pub const TAIL_LIFT_ANCHOR: [f64; 2] = [-0.12405732538466584, 0.0];
pub const TAIL_MIRROR_SPAN: bool = true;
pub const TAIL_TAIL_CD0: f64 = 0.004301695472429156;
pub const TAIL_TAIL_EFFICIENCY: f64 = 0.7;
pub const TAIL_TAIL_CM: f64 = 0.0;

pub const FIN_SECTIONS: &[SectionRow] = &[
    SectionRow {
        quarter_chord_frd_m: [-3.5, 0.0, -1.275],
        chord_m: 0.4979027903703703,
    },
    SectionRow {
        quarter_chord_frd_m: [-3.5, 0.0, 0.075],
        chord_m: 0.4979027903703703,
    },
];
pub const FIN_STRIP_FRACTIONS: &[f64] = &[0.0, 0.25, 0.5, 0.75, 1.0];
pub const FIN_LIFT_ANCHOR: [f64; 2] = [0.0, 0.0];
pub const FIN_MIRROR_SPAN: bool = false;
pub const FIN_TAIL_CD0: f64 = 0.004477632926362059;
pub const FIN_TAIL_EFFICIENCY: f64 = 0.7;
pub const FIN_TAIL_CM: f64 = 0.0;

pub const POLAR_ROWS: &[PolarRow] = &[
    PolarRow {
        alpha_rad: -0.2,
        lift: -0.4426164644394147,
        induced_drag: 0.0020795880971254056,
        profile_drag: 0.030718887132187213,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: 0.15290563074251207,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: -0.15,
        lift: -0.1358426340070239,
        induced_drag: 0.00019588193319088147,
        profile_drag: 0.021602023378610377,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: 0.11467922305688402,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: -0.1,
        lift: 0.17093119642536692,
        induced_drag: 0.00031014505307014133,
        profile_drag: 0.016920390640287143,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: 0.07645281537125603,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: -0.05,
        lift: 0.47770502685775773,
        induced_drag: 0.002422377456763185,
        profile_drag: 0.015195578578799631,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: 0.03822640768562802,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.0,
        lift: 0.7844788572901485,
        induced_drag: 0.006532579144270013,
        profile_drag: 0.014949176855729988,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.0,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.05,
        lift: 1.0912526877225392,
        induced_drag: 0.012640750115590621,
        profile_drag: 0.015195578578799631,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.03822640768562802,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.1,
        lift: 1.3980265181549303,
        induced_drag: 0.02074689037072502,
        profile_drag: 0.016920390640287143,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.07645281537125603,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.14921760787408836,
        lift: 1.6999999999999997,
        induced_drag: 0.03067750504682606,
        profile_drag: 0.02149846273403671,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.11408106224938157,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.2,
        lift: 1.5,
        induced_drag: 0.023883870711196766,
        profile_drag: 0.030718887132187213,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.15290563074251207,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.26,
        lift: 1.38,
        induced_drag: 0.02021530816995694,
        profile_drag: 0.04959523033310652,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.19877731996526565,
        yaw_moment: 0.0,
    },
    PolarRow {
        alpha_rad: 0.35,
        lift: 1.28,
        induced_drag: 0.017391703899211016,
        profile_drag: 0.0994649678686179,
        side_force: 0.0,
        roll_moment: 0.0,
        pitch_moment: -0.26758485379939606,
        yaw_moment: 0.0,
    },
];
