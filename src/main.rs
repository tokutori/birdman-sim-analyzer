//! birdman-sim-analyzer: evaluation of `birdman-sim-physics` against
//! measured flight data. See README.md for purpose, data policy and the
//! versioning/pinning policy. Evaluation only; not a blocking gate.
//!
//! Module map: [`cli`] fixes what a command line means,
//! [`experiments`] and [`monte_carlo`] fly the flights,
//! [`report`] formats CSV/Markdown results and
//! [`interpretation`] reads computed values back as factual
//! summary sentences (no causal attribution is generated).

mod aircraft;
mod analysis;
mod cli;
mod control;
mod division;
mod experiments;
mod factory;
mod interpretation;
mod monte_carlo;
mod report;
mod sim;
mod survival;

use std::error::Error;
use std::process::ExitCode;

use cli::Mode;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match cli::parse(args)? {
        Mode::Linearize {
            speed_mps,
            sensitivity,
        } => {
            if sensitivity {
                print!("{}", analysis::derivative_sensitivity::report(speed_mps));
            } else {
                print!("{}", analysis::linearization::report(speed_mps));
            }
            println!("{}", report::provenance(None, None));
            Ok(())
        }
        Mode::Probe => sim::probe_signs(),
        Mode::Comparison(args) => experiments::run_comparison(args),
        Mode::LogFile(args) => experiments::run_second_test(args),
        Mode::CustomExit(args) => experiments::run_custom_exit(*args),
        Mode::Survival250(args) => survival::run_survival250(
            args.runs,
            args.set,
            args.seed_set,
            &args.axes,
            &args.controllers,
            &args.out_dir,
        ),
    }
}
