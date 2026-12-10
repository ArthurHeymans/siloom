#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_arch_gowin::{GowinNamesArchive, LoadedGowinNames};

fuzz_target!(|data: &[u8]| {
    let _ = GowinNamesArchive::from_bytes(data);
    let _ = LoadedGowinNames::from_bytes(data);
});
