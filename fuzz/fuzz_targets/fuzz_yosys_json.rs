#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_ir::Netlist;

fuzz_target!(|data: &[u8]| {
    if let Ok(s) = std::str::from_utf8(data)
        && let Ok(nl) = Netlist::from_yosys_json(s, None)
    {
        let _ = nl.check_consistency();
    }
});
