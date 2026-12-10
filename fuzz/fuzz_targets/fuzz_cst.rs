#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_arch_gowin::GowinCst;

fuzz_target!(|data: &[u8]| {
    if let Ok(s) = std::str::from_utf8(data) {
        let _ = GowinCst::parse(s);
        let _ = siloom_board::parse_gowin_cst(s);
    }
});
