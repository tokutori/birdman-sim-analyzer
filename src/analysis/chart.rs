//! Overlay chart rendering (altitude and airspeed versus time since
//! platform exit) for the measured flight and the simulated flights.

use std::error::Error;
use std::path::Path;

use plotters::prelude::*;

use crate::analysis::metrics::SeriesPoint;

/// One named series drawn on both panels.
pub struct ChartSeries<'a> {
    /// Legend label.
    pub label: &'a str,
    /// Series colour as an RGB triple.
    pub color: (u8, u8, u8),
    /// Points of the series.
    pub points: &'a [SeriesPoint],
}

/// Draws the two-panel overlay chart to a PNG file. `title` captions the
/// altitude panel; the airspeed panel carries no caption.
pub fn draw_overlay(
    path: &Path,
    title: &str,
    series: &[ChartSeries<'_>],
    max_time_s: f64,
) -> Result<(), Box<dyn Error>> {
    let root = BitMapBackend::new(path, (1280, 840)).into_drawing_area();
    root.fill(&WHITE)?;
    let panels = root.split_evenly((2, 1));

    draw_panel(
        &panels[0],
        series,
        max_time_s,
        "Altitude above water (m)",
        0.0..14.0,
        |point| point.altitude_m,
        title,
    )?;
    draw_panel(
        &panels[1],
        series,
        max_time_s,
        "Airspeed (m/s)",
        0.0..13.0,
        |point| point.airspeed_mps,
        "",
    )?;
    root.present()?;
    Ok(())
}

fn draw_panel(
    area: &DrawingArea<BitMapBackend<'_>, plotters::coord::Shift>,
    series: &[ChartSeries<'_>],
    max_time_s: f64,
    y_label: &str,
    y_range: std::ops::Range<f64>,
    value: impl Fn(&SeriesPoint) -> f64,
    caption: &str,
) -> Result<(), Box<dyn Error>> {
    let mut chart = ChartBuilder::on(area)
        .caption(caption, ("sans-serif", 20))
        .margin(10)
        .x_label_area_size(35)
        .y_label_area_size(55)
        .build_cartesian_2d(0.0..max_time_s, y_range)?;
    chart
        .configure_mesh()
        .x_desc("Time since platform exit (s)")
        .y_desc(y_label)
        .draw()?;
    for item in series {
        let color = RGBColor(item.color.0, item.color.1, item.color.2);
        chart
            .draw_series(LineSeries::new(
                item.points.iter().map(|point| (point.t_s, value(point))),
                &color,
            ))?
            .label(item.label)
            .legend(move |(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], color));
    }
    chart
        .configure_series_labels()
        .background_style(WHITE.mix(0.85))
        .border_style(BLACK)
        .draw()?;
    Ok(())
}
