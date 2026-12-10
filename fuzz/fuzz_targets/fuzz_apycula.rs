#![no_main]
//! Input: `<family>\n<part>\n<raw msgpack payload>`. This target xz-compresses
//! the payload so mutations reach the msgpack decoder instead of failing the
//! xz checksum.
use libfuzzer_sys::fuzz_target;
use siloom_arch_gowin::{GowinArch, GowinDevice, GowinNamesArchive};

fuzz_target!(|data: &[u8]| {
    let mut fields = data.splitn(3, |&b| b == b'\n');
    let (Some(family), Some(part), Some(payload)) = (fields.next(), fields.next(), fields.next())
    else {
        return;
    };
    let (Ok(family), Ok(part)) = (std::str::from_utf8(family), std::str::from_utf8(part)) else {
        return;
    };
    let mut xz = Vec::new();
    lzma_rs::xz_compress(&mut &payload[..], &mut xz).expect("in-memory xz compression");
    if let Ok(dev) = GowinDevice::from_apycula_msgpack_xz(&xz, family, part, None) {
        let _ = GowinArch::from_device(&dev);
        let _ = GowinNamesArchive::from_device(&dev, 0);
    }
});
