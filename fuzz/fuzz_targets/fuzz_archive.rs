#![no_main]
use libfuzzer_sys::fuzz_target;
use siloom_archive::LoadedArchive;

fuzz_target!(|data: &[u8]| {
    if let Ok(archive) = LoadedArchive::from_bytes(data) {
        let _ = archive.upstream_digest();
        let _ = siloom_physdb::DeviceView::fast_router_graph(&archive);
    }
});
