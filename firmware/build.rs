//! Picks each firmware's memory layout (linker script).
//!
//! * `flight` and `bench`: teensy4-bsp's `t4link.x` (code in ITCM, 192 KB).
//! * `selftest`: the same layout with more ITCM (320 KB) for every part's tests.
//!   Code still runs from ITCM, so the test timings match the flight firmware.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    if !std::env::var("TARGET").unwrap_or_default().starts_with("thumbv7em") {
        return;
    }
    println!("cargo:rustc-link-arg-bin=flight=-Tt4link.x");
    println!("cargo:rustc-link-arg-bin=bench=-Tt4link.x");

    use imxrt_rt::{Family, FlexRamBanks, Memory, RuntimeBuilder};
    // Same as teensy4-bsp's build.rs, except the ITCM/DTCM split (16 banks of 32 KB).
    RuntimeBuilder::from_flexspi(Family::Imxrt1060, 1984 * 1024)
        .flexram_banks(FlexRamBanks {
            ocram: 0,
            itcm: 10,
            dtcm: 6,
        })
        .heap(Memory::Ocram)
        .heap_size(0)
        .stack(Memory::Dtcm)
        .stack_size(64 * 1024)
        .vectors(Memory::Dtcm)
        .text(Memory::Itcm)
        .data(Memory::Dtcm)
        .bss(Memory::Dtcm)
        .uninit(Memory::Ocram)
        .linker_script_name("selftest_link.x")
        .build()
        .unwrap();
    println!("cargo:rustc-link-arg-bin=selftest=-Tselftest_link.x");
}
