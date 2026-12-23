use std::io::Write;
use std::path::Path;

fn main() {
    // ESP-IDF's build passes the chip's name (esp32s3, esp32p4, ...) on as a cfg; the code
    // names each chip it builds for, so their cfgs are declared, set in a build or not.
    println!("cargo::rustc-check-cfg=cfg(esp32s2, esp32s3, esp32p4, esp32c5, esp32c6, raw_panic)");
    embuild::espidf::sysenv::output();
    // src/crash.rs keeps every crash's reason, ESP-IDF's own included. BACKPACK_RAW_PANIC=1
    // leaves ESP-IDF's handler alone, for debugging a crash that the wrapper, running from
    // flash, could not survive (one with the flash cache off).
    println!("cargo::rerun-if-env-changed=BACKPACK_RAW_PANIC");
    if std::env::var_os("BACKPACK_RAW_PANIC").is_some() {
        println!("cargo::rustc-cfg=raw_panic");
    } else {
        println!("cargo::rustc-link-arg=-Wl,--wrap=esp_panic_handler");
    }
    // The flash back at full speed when no PSRAM is found (components/psram_speed). Every S3
    // build has PSRAM on.
    if std::env::var("MCU").as_deref() == Ok("esp32s3") {
        println!("cargo::rustc-link-arg=-Wl,--wrap=esp_psram_impl_enable");
    }
    println!("cargo::rerun-if-env-changed=MCU");
    // The status page, gzipped: browsers take it so, and it is a third of the size. Named,
    // as the line above makes Cargo rerun this script only for what it is told to watch.
    println!("cargo::rerun-if-changed=src/status.html");
    let page = std::fs::read("src/status.html").expect("reading src/status.html");
    let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::best());
    gz.write_all(&page).expect("gzipping the status page");
    let out = std::env::var("OUT_DIR").expect("OUT_DIR");
    std::fs::write(Path::new(&out).join("status.html.gz"), gz.finish().expect("gzipping the status page"))
        .expect("writing the gzipped status page");
}
