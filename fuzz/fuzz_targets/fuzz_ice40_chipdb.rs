#![no_main]
//! Input: `<package>\n<IceStorm chipdb text>`. Feeds the PnR loader and the
//! verifier's independent chipdb parser the same text.
use libfuzzer_sys::fuzz_target;
use siloom_arch_ice40::{Ice40Arch, Ice40Device};
use siloom_verify::Ice40BitDb;

fuzz_target!(|data: &[u8]| {
    let Ok(s) = std::str::from_utf8(data) else {
        return;
    };
    let Some((package, chipdb)) = s.split_once('\n') else {
        return;
    };
    if let Ok(dev) = Ice40Device::from_icestorm_chipdb(chipdb, package) {
        let _ = Ice40Arch::for_device(&dev);
    }
    let _ = Ice40BitDb::parse(chipdb);
});
