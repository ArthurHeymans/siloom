#![no_main]
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    if let Ok(s) = std::str::from_utf8(data) {
        let _ = siloom_arch_ice40::Ice40Pcf::parse(s);
        let _ = siloom_verify::Ice40Pcf::parse(s);
        let _ = siloom_board::parse_ice40_pcf(s);
    }
});
