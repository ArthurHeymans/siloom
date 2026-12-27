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
    // Mutated loops often never end. Reaching the normal limit takes longer here
    // than libFuzzer waits; the longest loop of the seeds has 2048 rounds.
    opts.max_loop_iters = 4096;
    opts.top = (!top.is_empty()).then(|| top.to_owned());
    let _ = elaborate_sv_source("fuzz.sv", src, &opts);
});
