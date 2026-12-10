#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_arch_ice40::Ice40Pcf;

fuzz_target!(|data: &[u8]| {
    if let Ok(s) = std::str::from_utf8(data) {
        let _ = Ice40Pcf::parse(s);
    }
});
