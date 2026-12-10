#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_ir::Netlist;

fuzz_target!(|data: &[u8]| {
    let Ok(s) = std::str::from_utf8(data) else {
        return;
    };
    if let Ok(nl) = Netlist::from_yosys_json(s, None) {
        let _ = nl.check_consistency();
    }
    // Gowin PNR JSON is Yosys-JSON shaped; the verifier reads it back.
    let _ = siloom_verify::gowin::GowinPnrDoc::parse(s, None);
});
