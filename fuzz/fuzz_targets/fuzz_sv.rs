#![no_main]
//! Input: `<ice40|gowin>\n<top or empty>\n<SystemVerilog source>`. Elaborates
//! with the frontend options of the selected `siloom` flow.
use libfuzzer_sys::fuzz_target;
use siloom_cli::targets::{gowin_frontend_options, ice40_frontend_options};
use siloom_frontend::elaborate_sv_source;

fuzz_target!(|data: &[u8]| {
    let Ok(s) = std::str::from_utf8(data) else {
        return;
    };
    let mut fields = s.splitn(3, '\n');
    let (Some(flow), Some(top), Some(src)) = (fields.next(), fields.next(), fields.next()) else {
        return;
    };
    let mut opts = match flow {
        "ice40" => ice40_frontend_options(),
        "gowin" => gowin_frontend_options(None),
        _ => return,
    };
    opts.top = (!top.is_empty()).then(|| top.to_owned());
    let _ = elaborate_sv_source("fuzz.sv", src, &opts);
});
