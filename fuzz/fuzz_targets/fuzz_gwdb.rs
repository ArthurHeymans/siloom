#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_arch_gowin::{GowinArch, GowinDevice};

fuzz_target!(|data: &[u8]| {
    if let Ok(src) = std::str::from_utf8(data)
        && let Ok(dev) = GowinDevice::from_gwdb(src)
    {
        let _ = GowinArch::from_device(&dev);
    }
});
