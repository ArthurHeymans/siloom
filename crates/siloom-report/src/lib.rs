//! Siloom design analysis and self-contained HTML reports.
//!
//! Provides structured design summary, timing, and congestion APIs, plus
//! offline single-file HTML/SVG visualization.

mod analysis;
mod design;
mod html;

pub use design::{Design, DesignError};
pub use html::render_html_report;

#[cfg(test)]
mod tests;
