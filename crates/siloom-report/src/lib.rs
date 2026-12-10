//! Siloom design analysis and self-contained HTML reports.
//!
//! Validates a placed-and-routed [`Design`] and renders it as one offline
//! HTML/SVG file with [`render_html_report`].

mod analysis;
mod design;
mod html;

pub use design::{Design, DesignError};
pub use html::render_html_report;

#[cfg(test)]
mod tests;
