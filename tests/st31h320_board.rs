//! The `st31h320` board against what was measured on silicon, with no vendor
//! image at all: the stand-in ROM and system area, and a probe program of
//! our own in user flash that records what the core and the registers read.
//!
//! The programs are `tests/fixtures/st31h320/probe.s` and `standby.s`,
//! assembled with GNU as (`arm-none-eabi-as`, then `objcopy -O binary`) and
//! linked at `0x0010_0100`; the bytes below are that output. Expected values:
//! `docs/platforms/st31h320.md`, "Measured on silicon".

#![cfg(feature = "machine-st31h320")]

mod common;
#[path = "st31h320/flash_delay.rs"]
mod flash_delay;
#[path = "st31h320/nes_timing.rs"]
mod nes_timing;
#[path = "st31h320/parity.rs"]
mod parity;
#[path = "st31h320/power_save.rs"]
mod power_save;
#[path = "st31h320/signature.rs"]
mod signature;
#[path = "st31h320/watchdog.rs"]
mod watchdog;

use std::sync::Arc;

use rsemu_bus::uart::{LinkEnd, Side};
use rsemu_core::clock::GlobalTime;
use rsemu_core::machine::Machine;
use rsemu_core::space::MemAttrs;
use rsemu_core::value::Width;

/// `probe.s`: stops the watchdog, records the core's and the registers'
/// values at `0x2000_1000`, then touches a bad address once.
const PROBE: [u8; 220] = [
    0x24, 0x48, 0x02, 0x21, 0x01, 0x60, 0x24, 0x4f, 0x24, 0x48, 0x25, 0x49, 0x01, 0x60, 0x02, 0x68,
    0x3a, 0x60, 0x24, 0x48, 0x01, 0x60, 0x24, 0x48, 0x01, 0x60, 0x02, 0x68, 0x7a, 0x60, 0x82, 0x68,
    0x81, 0x60, 0x82, 0x68, 0xba, 0x60, 0x21, 0x48, 0x02, 0x68, 0xfa, 0x60, 0x82, 0x68, 0x3a, 0x61,
    0xc2, 0x68, 0x7a, 0x61, 0x42, 0x69, 0xba, 0x61, 0x1d, 0x48, 0x02, 0x68, 0xfa, 0x61, 0x1d, 0x48,
    0x02, 0x68, 0x3a, 0x62, 0x1c, 0x48, 0x02, 0x68, 0x7a, 0x62, 0x1c, 0x48, 0x02, 0x68, 0xba, 0x62,
    0xc2, 0x6a, 0xfa, 0x62, 0x82, 0x69, 0x3a, 0x63, 0x19, 0x48, 0x02, 0x68, 0x7a, 0x63, 0x42, 0x68,
    0xba, 0x63, 0x18, 0x48, 0x02, 0x68, 0xfa, 0x63, 0x17, 0x48, 0x02, 0x78, 0x43, 0x78, 0x12, 0x02,
    0x1a, 0x43, 0x3a, 0x64, 0x15, 0x49, 0x79, 0x64, 0x15, 0x48, 0x02, 0x68, 0xba, 0x64, 0x93, 0x09,
    0x04, 0xd1, 0x40, 0x21, 0x01, 0x60, 0x13, 0x48, 0x02, 0x68, 0xfe, 0xe7, 0x12, 0x49, 0xf9, 0x64,
    0xfe, 0xe7, 0x00, 0x00, 0x08, 0x2b, 0x00, 0x40, 0x00, 0x10, 0x00, 0x20, 0x00, 0xe1, 0x00, 0xe0,
    0xff, 0xff, 0xff, 0xff, 0x80, 0xe1, 0x00, 0xe0, 0x00, 0xe4, 0x00, 0xe0, 0x00, 0xed, 0x00, 0xe0,
    0x1c, 0xe0, 0x00, 0xe0, 0x90, 0xed, 0x00, 0xe0, 0x08, 0xe0, 0x00, 0xe0, 0x80, 0x21, 0x00, 0x40,
    0x80, 0x28, 0x00, 0x40, 0x10, 0x2b, 0x00, 0x40, 0x07, 0x00, 0x80, 0x00, 0x1e, 0xab, 0xa1, 0x5c,
    0x8c, 0x21, 0x00, 0x40, 0x00, 0x30, 0x00, 0x40, 0x0d, 0xf0, 0x0d, 0x60,
];

/// `standby.s`: reads a timer, sleeps (WFE with SLEEPDEEP) until a character
/// arrives on IO, reads the timer again and receives the character.
const STANDBY: [u8; 152] = [
    0x19, 0x48, 0x02, 0x21, 0x01, 0x60, 0x19, 0x4f, 0x19, 0x48, 0x00, 0x21, 0x01, 0x60, 0x19, 0x48,
    0x04, 0x21, 0x01, 0x60, 0x18, 0x48, 0x04, 0x21, 0x81, 0x60, 0x01, 0x21, 0x41, 0x62, 0x00, 0x21,
    0x81, 0x62, 0x05, 0x21, 0x81, 0x60, 0x15, 0x48, 0x15, 0x49, 0xc1, 0x60, 0x15, 0x49, 0x41, 0x60,
    0x01, 0x21, 0x81, 0x60, 0x01, 0x68, 0x39, 0x60, 0x13, 0x4a, 0x04, 0x21, 0x11, 0x60, 0x40, 0xbf,
    0x20, 0xbf, 0x20, 0xbf, 0x01, 0x68, 0x79, 0x60, 0x00, 0x21, 0x11, 0x60, 0x0f, 0x48, 0x01, 0x68,
    0xb9, 0x60, 0x09, 0x48, 0x81, 0x6a, 0x00, 0x29, 0xfc, 0xd0, 0x0d, 0x48, 0x01, 0x78, 0xf9, 0x60,
    0x0c, 0x49, 0x39, 0x61, 0xfe, 0xe7, 0x00, 0x00, 0x08, 0x2b, 0x00, 0x40, 0x00, 0x10, 0x00, 0x20,
    0x94, 0x55, 0x00, 0x40, 0x94, 0x21, 0x00, 0x40, 0x00, 0x25, 0x00, 0x40, 0x00, 0x20, 0x00, 0x40,
    0x00, 0x02, 0x00, 0x00, 0xff, 0xff, 0x00, 0x00, 0x10, 0xed, 0x00, 0xe0, 0x80, 0x27, 0x00, 0x40,
    0x00, 0xc0, 0x00, 0x41, 0x1e, 0xab, 0xa1, 0x5c,
];

fn board() -> Machine {
    board_with(&PROBE).0
}

/// The catalog board, with `probe` at the user-code entry point `0x100` and
/// the reader's end of the ISO 7816 link.
fn board_with(probe: &[u8]) -> (Machine, Arc<LinkEnd>) {
    board_with_images(probe, [])
}

fn board_with_images(
    probe: &[u8],
    images: impl IntoIterator<Item = (&'static str, Vec<u8>)>,
) -> (Machine, Arc<LinkEnd>) {
    let catalog = common::catalog();
    let entry = catalog.machine("st31h320").expect("in the catalog");
    let mut flash = vec![0xffu8; 0x100 + probe.len()];
    flash[0x100..].copy_from_slice(probe);
    let mut options = catalog.build_options();
    options.realize.media.insert("st31-flash", flash);
    for (name, image) in images {
        options.realize.media.insert(name, image);
    }
    let link = rsemu_bus::uart::links::open(&options.realize.hosts, "iso7816").expect("link");
    let m = rsemu_core::machine::build(entry.name, entry.source, catalog.registry(), &options)
        .unwrap_or_else(|e| panic!("does not realize: {e}"));
    (m, link.end(Side::A))
}

fn word(m: &Machine, addr: u32) -> u32 {
    m.space("se.mem")
        .expect("space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .map(|v| v as u32)
        .unwrap_or(0xdead_beef)
}

#[test]
fn the_core_and_registers_read_as_on_silicon() {
    let mut m = board();
    m.run_for(GlobalTime::from_nanos(5_000_000)).expect("runs");
    let r = |i: u32| word(&m, 0x2000_1000 + 4 * i);
    let got = [
        ("ISER all ones", r(0), 0x1ff),
        ("IPR0 all ones", r(1), 0xc0c0_c0c0),
        ("IPR2 only IRQ8 implemented", r(2), 0xc0),
        ("CPUID", r(3), 0x410c_c300),
        ("VTOR at reset", r(4), 0),
        ("AIRCR", r(5), 0xfa05_0000),
        ("CCR", r(6), 0x208),
        ("SYST_CALIB", r(7), 0x8000_0000),
        ("MPU_TYPE", r(8), 0x800),
        ("ACTLR", r(9), 0),
        ("SEC reserved 0x4000_2180", r(10), 0xffff_ffff),
        ("SEC_STEP_COUNT_INC", r(11), 0x7ff),
        ("SYS_DIS_IP", r(13), 0x7fbd_6a20),
        ("SYS_MEM_SIZE", r(14), 3),
        ("WDT_STAT after STOP", r(15), 2),
        ("product ID", r(16), 0x00de),
        ("probe ran", r(17), 0x5ca1_ab1e),
    ];
    let wrong: Vec<String> = got
        .iter()
        .filter(|(_, v, want)| v != want)
        .map(|(n, v, want)| format!("{n}: {v:#x}, silicon {want:#x}"))
        .collect();
    // SEC_STAT: 0xDE2 with RST high (TRNG_BUSY, bit 0, is clear: no
    // TRNG_VAL read yet).
    let stat = r(12);
    assert_eq!(stat, 0xde2, "SEC_STAT {stat:#x}");
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

#[test]
fn a_bad_address_is_a_warm_reset_with_addr_err_and_warm_rst_kept() {
    let mut m = board();
    m.run_for(GlobalTime::from_nanos(10_000_000)).expect("runs");
    // Second boot: SEC_ICR as found = WARM_RST 01 | ADDR_ERR.
    assert_eq!(
        word(&m, 0x2000_1000 + 4 * 18),
        0x41,
        "SEC_ICR after the bad address"
    );
    assert_eq!(
        word(&m, 0x2000_1000 + 4 * 19),
        0x600d_f00d,
        "the probe ran again after the reset"
    );
}

/// Standby: WFE with SLEEPDEEP stops every clock (a STABLE timer does not
/// count across it, as measured), a character starting on IO wakes the chip,
/// and STBY_STAT records an IART wake-up.
#[test]
fn standby_stops_the_clocks_and_a_character_on_io_wakes_it() {
    use rsemu_core::host::chardev::CharDevice;
    let (mut m, reader) = board_with(&STANDBY);
    m.run_for(GlobalTime::from_nanos(2_000_000)).expect("runs");
    let before = word(&m, 0x2000_1000);
    assert_eq!(word(&m, 0x2000_1004), 0, "still asleep");
    reader.write(&[0x5a]);
    m.run_for(GlobalTime::from_nanos(2_000_000)).expect("runs");
    let after = word(&m, 0x2000_1004);
    assert_eq!(word(&m, 0x2000_1010), 0x5ca1_ab1e, "the probe finished");
    // 2 ms of sleep is ~27 500 STABLE ticks; across the WFE the timer moves
    // only by the few instructions around it.
    assert!(
        before - after < 100,
        "the timer counted {} ticks across the sleep",
        before - after
    );
    assert_eq!(word(&m, 0x2000_1008) & 4, 4, "STBY_STAT.IART_WAKEUP");
    assert_eq!(
        word(&m, 0x2000_100c),
        0x5a,
        "the waking character was received"
    );
}

/// Call each stand-in from Thumb code with three arguments. Store r0 after
/// each return at 0x2000_1000, then park. The literal pool follows each call.
fn service_probe(calls: &[(u32, [u32; 3])]) -> Vec<u8> {
    // Stop the watchdog as in probe.s. ldr r4, =WDT_CTRL; movs r5, #2;
    // str r5, [r4]; b past the literal.
    let mut code = vec![0x01, 0x4c, 2, 0x25, 0x25, 0x60, 1, 0xe0, 8, 0x2b, 0, 0x40];
    for (i, &(slot, args)) in calls.iter().enumerate() {
        // ldr r0..r3, [pc, #imm]; blx r3; ldr r4, [pc, #imm]; str r0, [r4];
        // b past the five literals. Each call occupies 36 bytes.
        for op in [
            0x4803u16, 0x4904, 0x4a04, 0x4b05, 0x4798, 0x4c05, 0x6020, 0xe009,
        ] {
            code.extend(op.to_le_bytes());
        }
        for value in args
            .into_iter()
            .chain([0x0080_6e91 + 4 * slot, 0x2000_1000 + 4 * i as u32])
        {
            code.extend(value.to_le_bytes());
        }
    }
    code.extend(0xe7feu16.to_le_bytes());
    code
}

fn services(calls: &[(u32, [u32; 3])]) -> Machine {
    let (mut m, _) = board_with(&service_probe(calls));
    // The reset entry and every ready call fit in the first quantum.
    m.run_quantum().unwrap();
    m
}

#[test]
fn reset_service_waits_for_the_stand_in_instruction() {
    let (mut m, _) = board_with(&0xe7feu16.to_le_bytes());
    // At 27.5 MHz the first two ticks read the vectors. Ending the
    // budget here must not service the branch before the CPU executes it.
    m.step_until(GlobalTime::from_nanos(73)).unwrap();
    assert_eq!(word(&m, 0x2000_0070), 0);
    // Three more ticks execute the hidden B . and run the loader.
    m.step_until(GlobalTime::from_nanos(182)).unwrap();
    assert_eq!(word(&m, 0x2000_0070), 0xb5);
}

#[test]
fn supplied_rom_and_system_area_execute_their_own_entries() {
    // Reset in the readable ROM sets r6 to a marker, then enters user flash.
    let mut rom = vec![0xff; 0x3800];
    rom[..4].copy_from_slice(&0x2000_2800u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x101u32.to_le_bytes());
    rom[0x100..0x108].copy_from_slice(&[
        0x33, 0x26, 1, 0x4b, 0x18, 0x47, 0xc0, 0x46, // MOVS r6,#0x33; LDR r3; BX r3; NOP
    ]);
    rom[0x108..0x10c].copy_from_slice(&0x0010_0101u32.to_le_bytes());
    // Slot 22 returns the ROM's marker. Slot 21 parks in the supplied
    // image, even though the four bytes match a stand-in exactly.
    let mut sys = vec![0xff; 0x7000];
    sys[0x6ee8..0x6eec].copy_from_slice(&[0x30, 0x46, 0x70, 0x47]); // MOV r0,r6; BX lr
    sys[0x6ee4..0x6ee8].copy_from_slice(&0x46c0_e7feu32.to_le_bytes());
    let code = service_probe(&[(22, [0; 3]), (21, [0; 3]), (22, [0; 3])]);
    let (mut m, _) = board_with_images(&code, [("st31-rom", rom), ("st31-sys", sys)]);
    m.run_quantum().unwrap();
    assert_eq!(word(&m, 0x2000_1000), 0x33);
    assert_eq!(word(&m, 0x2000_1004), 0);
    assert_eq!(word(&m, 0x2000_1008), 0);
}

#[test]
fn flash_driver_configuration_status_and_profile() {
    let mut m = services(&[
        (1, [1, 0, 0]),
        (20, [0x80, 0, 0]),
        (2, [0; 3]),
        (12, [6, 0, 0]),
        (12, [9, 0, 0]),
        (13, [0; 3]),
        (10, [0x0900, 0x2000_1020, 0x2000_1024]),
        (10, [0x0a00, 0x2000_1020, 0x2000_1024]),
    ]);
    assert_eq!(word(&m, 0x4000_2408), 0xc2);
    assert_eq!(word(&m, 0x2000_1008), 0);
    assert_eq!(word(&m, 0x2000_100c), 0);
    assert_eq!(word(&m, 0x2000_1010), 1);
    assert_eq!(word(&m, 0x2000_1014), 6);
    assert_eq!(word(&m, 0x2000_1018), 1);
    assert_eq!(word(&m, 0x2000_101c), 0);
    assert_eq!(word(&m, 0x2000_1024), 0);

    let saved = m.save().unwrap();
    let expected = m.state_hash().unwrap();
    m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
    m.load(&saved).unwrap();
    assert_eq!(m.state_hash().unwrap(), expected);
}

#[test]
fn system_information_reports_the_installed_chip_and_inclusive_memory_limits() {
    let info = 0x2000_1100;
    let m = services(&[(22, [0; 3]), (22, [info, 0, 0])]);
    assert_eq!(word(&m, 0x2000_1000), 0x70);
    assert_eq!(word(&m, 0x2000_1004), 0x70);
    assert_eq!(word(&m, info), word(&m, 0x0080_0000));
    assert_eq!(word(&m, info + 4), word(&m, 0x0080_0004));
    assert_eq!(word(&m, info + 8), 0x00de_00de);
    assert_eq!(word(&m, info + 0x1c), 0x2000_0000);
    assert_eq!(word(&m, info + 0x20), 0x2000_27ff);
    assert_eq!(word(&m, info + 0x24), 0x0010_0000);
    assert_eq!(word(&m, info + 0x28), 0x0014_ffff);
    assert_eq!(word(&m, info + 0x30), 0x0010_007f);
}

#[test]
fn flash_wait_returns_only_for_a_matching_status_bit() {
    // The last wait needs a scan completion. The first three are ready.
    let mut m = services(&[
        (17, [0x40, 0, 0]),
        (18, [0x40, 0, 0]),
        (19, [0x40, 0, 0]),
        (22, [0; 3]),
        (19, [0x20, 0, 0]),
        (22, [0; 3]),
    ]);
    assert_eq!(word(&m, 0x2000_100c), 0x70);
    assert_eq!(word(&m, 0x2000_1014), 0);
    m.run_quantum().unwrap();
    assert_eq!(word(&m, 0x2000_1014), 0, "still waiting");
    // Start a scan. FSOP[5] sets FSTAT[5], releasing the waiting slot.
    m.space("se.mem")
        .unwrap()
        .write(0x4000_2410, Width::U32, 0x20, MemAttrs::DEFAULT)
        .unwrap();
    m.run_quantum().unwrap();
    assert_eq!(word(&m, 0x2000_1014), 0x70);
}

#[test]
fn unsupported_calls_and_out_of_bounds_outputs_report_refusal() {
    let m = services(&[(22, [0x2000_27f0, 0, 0]), (24, [0; 3])]);
    assert_eq!(word(&m, 0x2000_1000), 0x80);
    assert_eq!(word(&m, 0x2000_1004), 0x80);
    assert_eq!(word(&m, 0x2000_27f0), 0);
}

#[test]
fn accelerator_completion_wakes_the_core_after_busy_is_observed() {
    // For each block point r0 at CTRL. OPC and STAT are the next two words.
    for (ctrl, wfe, op, done) in [(0x4000_238cu32, 128, 5, 0), (0x4000_2628, 1, 3, 2)] {
        // ldr r4, =CLK_PARK; movs r5, #0; str r5, [r4]; b past literal
        let mut code = vec![1, 0x4c, 0, 0x25, 0x25, 0x60, 1, 0xe0, 0x94, 0x55, 0, 0x40];
        for insn in [
            0x4806u16,
            0x4a07, // ldr r0, =CTRL; ldr r2, =results
            0x2100 | wfe,
            0x6001, // enable completion event
            0x2100 | op,
            0x6041, // launch
            0x6881,
            0x6011, // store first status
            0x6051, // initialize the second word to BUSY too
            0xbf00, // align the literal pool
            0xbf20, // wfe
            0x6881,
            0x6051, // store final status
            0xe7fe, // park
        ] {
            code.extend(insn.to_le_bytes());
        }
        code.extend(ctrl.to_le_bytes());
        code.extend(0x2000_1000u32.to_le_bytes());
        let (mut m, _) = board_with(&code);
        // Step inside the default 1 ms quantum, far enough to launch
        // the command while it is still busy.
        m.step_until(GlobalTime::from_nanos(5_000)).unwrap();
        assert_eq!(word(&m, 0x2000_1000), 1);
        assert_eq!(word(&m, ctrl + 8), 1);
        assert_eq!(word(&m, 0x2000_1004), 1);
        let snapshot = m.save().unwrap();
        for _ in 0..2 {
            m.step_until(GlobalTime::from_nanos(35_000)).unwrap();
            assert_eq!(word(&m, ctrl + 8), done);
            assert_eq!(word(&m, 0x2000_1004), done);
            m.load(&snapshot).unwrap();
        }
    }
}

#[test]
fn idle_service_sleeps_until_io_and_leaves_unread_input_alone() {
    use rsemu_core::host::chardev::CharDevice;

    for pending in [false, true] {
        let mut code = Vec::new();
        // Unpark, select single-byte reception, set JSCR and optionally
        // wait for an incoming character before calling the idle hook.
        for (address, value) in [(0x4000_5594u32, 0u8), (0x4000_55a0, 3), (0x4000_2508, 1)] {
            code.extend([1, 0x4c, value, 0x25, 0x25, 0x60, 1, 0xe0]);
            code.extend(address.to_le_bytes());
        }
        if pending {
            // r4 = IART_CTRL. Poll IART_STAT.RX_FULL.
            for op in [0x68a5u16, 0x07ed, 0xd5fc, 0xbf00] {
                code.extend(op.to_le_bytes());
            }
        }
        code.extend(service_probe(&[(21, [0; 3]), (22, [0; 3])]));
        let (mut m, reader) = board_with(&code);
        m.step_until(GlobalTime::from_nanos(50_000)).unwrap();
        m.step_until(GlobalTime::from_nanos(100_000)).unwrap();
        assert_eq!(word(&m, 0x2000_1004), 0);
        if !pending {
            assert_eq!(word(&m, 0x4000_5580), 5, "sleep clock profile");
            assert_eq!(word(&m, 0x4000_5594), 1 << 6);
            assert_eq!(word(&m, 0x4000_55a0), 0);
        }
        let saved = m.save().unwrap();
        m.load(&saved).unwrap();
        reader.write(&[0x5a]);
        m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
        assert_eq!(word(&m, 0x2000_1000), 0);
        assert_eq!(word(&m, 0x2000_1004), 112, "returned from idle");
        assert_eq!(word(&m, 0x4000_5580), 0x1f);
        assert_eq!(word(&m, 0x4000_5594), 0);
        assert_eq!(word(&m, 0x4000_55a0), 3);
        assert_eq!(word(&m, 0x4000_2510) & 1, 1, "RX_FULL remains set");
        assert_eq!(word(&m, 0x4000_251c), 0x5a);
    }
}

#[test]
fn flash_services_respect_the_reserved_prefix_and_whole_erase_units() {
    let mut m = services(&[
        (9, [0, 0x0010_007f, 0]),
        (3, [0x0010_007f, 0, 0]),
        (4, [0x0010_00ff, 0, 0]),
        (5, [0x0010_7fff, 0, 0]),
        (8, [0x1234_5678, 0x0010_0080, 0]),
        (8, [0, 0x0014_fffe, 0]),
    ]);
    // The first quantum ends when programming finishes. Resume the
    // caller to collect its status and the final invalid-word result.
    m.step_until(GlobalTime::from_nanos(1_000_000)).unwrap();
    for (i, result) in [0x80, 0x80, 0x80, 0x80, 0, 0x80].into_iter().enumerate() {
        assert_eq!(word(&m, 0x2000_1000 + 4 * i as u32), result);
    }
    assert_eq!(word(&m, 0x0010_007c), u32::MAX);
    assert_eq!(word(&m, 0x0010_0080), 0x1234_5678);
    assert_eq!(word(&m, 0x0014_fffc), u32::MAX);
}

#[test]
fn flash_services_wait_for_completion_and_resume_across_snapshots() {
    const FSTAT: u32 = 0x4000_2404;
    const DEST: u32 = 0x0010_0800;
    for (slot, args, us) in [
        (7, [0, DEST, 0], 530),      // zero a full page
        (6, [0, 66, DEST - 1], 550), // one byte on either side of a full page
        (3, [DEST, 0, 0], 1650),
        (4, [DEST, 0, 0], 2800),
    ] {
        let program = service_probe(&[(slot, args), (22, [0; 3])]);
        let (mut m, _) = board_with(&program);
        let erase = matches!(slot, 3 | 4);
        if erase {
            m.space("se.mem")
                .unwrap()
                .write(DEST.into(), Width::U32, 0, MemAttrs::DEBUG)
                .unwrap();
        }
        m.step_until(GlobalTime::from_nanos(50_000)).unwrap();
        assert_eq!(word(&m, FSTAT), 1, "slot {slot} did not launch");
        assert_eq!(word(&m, DEST), if erase { u32::MAX } else { 0 });
        if slot == 6 {
            assert_eq!(word(&m, DEST - 4), 0x00ff_ffff);
            assert_eq!(word(&m, DEST + 64), 0xffff_ff00);
        }
        let snapshot = m.save().unwrap();
        let mut end = None;
        for _ in 0..2 {
            m.step_until(GlobalTime::from_nanos((us - 10) * 1000))
                .unwrap();
            assert_eq!(word(&m, FSTAT), 1);
            assert_eq!(word(&m, 0x2000_1004), 0, "returned too early");
            m.step_until(GlobalTime::from_nanos((us + 15) * 1000))
                .unwrap();
            assert_eq!(word(&m, FSTAT), 0x41);
            assert_eq!(word(&m, 0x2000_1000), 0, "program/erase status");
            assert_eq!(word(&m, 0x2000_1004), 112, "caller did not resume");
            let hash = m.state_hash().unwrap();
            assert_eq!(*end.get_or_insert(hash), hash);
            m.load(&snapshot).unwrap();
        }
    }
}

#[test]
fn a_direct_flash_command_uses_the_selected_clock_and_releases_a_wait_slot() {
    for slot in [17, 18, 19] {
        check_clocked_flash_wait(slot);
    }
}

fn check_clocked_flash_wait(slot: u32) {
    const FCTL: u32 = 0x4000_2400;
    const DEST: u32 = 0x0010_0800;
    // Wait until the host's store has cleared FSTAT.READY. Then
    // enter the synthetic wait slot with READY as its mask.
    let mut code = Vec::new();
    for op in [
        0x4c02u16, // ldr r4, =FSTAT
        0x6825,    // poll: ldr r5, [r4]
        0x066d,    // lsls r5, r5, #25
        0xd4fc,    // bmi poll
        0xe002, 0xbf00, // skip literal
    ] {
        code.extend(op.to_le_bytes());
    }
    code.extend((FCTL + 4).to_le_bytes());
    code.extend(service_probe(&[(slot, [0x40, 0, 0]), (22, [0; 3])]));
    let (mut m, _) = board_with(&code);
    m.step_until(GlobalTime::from_nanos(5_000)).unwrap();
    set_word(&m, 0x4000_5580, 0x100); // switch to the 7.5 MHz external clock
    m.step_until(GlobalTime::from_nanos(10_000)).unwrap();
    set_word(&m, FCTL, 1);
    set_word(&m, DEST, 0x0123_4567);
    set_word(&m, FCTL, 0);
    assert_eq!(word(&m, FCTL + 4), 1);
    m.step_until(GlobalTime::from_nanos(49_000)).unwrap();
    assert_eq!(word(&m, FCTL + 4), 1);
    assert_eq!(word(&m, 0x2000_1004), 0);
    let busy = m.save().unwrap();
    m.step_until(GlobalTime::from_nanos(51_000)).unwrap();
    assert_eq!(word(&m, FCTL + 4), 0x41);
    m.step_until(GlobalTime::from_nanos(70_000)).unwrap();
    assert_eq!(word(&m, 0x2000_1004), 112);
    m.load(&busy).unwrap();
    m.step_until(GlobalTime::from_nanos(70_000)).unwrap();
    assert_eq!(word(&m, 0x2000_1004), 112, "slot {slot} after restore");
}

#[test]
fn programming_user_otp_clears_bits_and_an_erase_raises_the_protection_event() {
    let m = services(&[]);
    let mem = m.space("se.mem").unwrap();
    for (mode, value) in [(1, 0x1234_5678), (1, 0xffff_0000), (2, 0)] {
        mem.write(0x4000_2400, Width::U32, mode, MemAttrs::DEFAULT)
            .unwrap();
        mem.write(0x0010_0040, Width::U32, value, MemAttrs::DEFAULT)
            .unwrap();
    }
    assert_eq!(word(&m, 0x0010_0040), 0x1234_0000);
    assert_ne!(word(&m, 0x4000_218c) & (1 << 4), 0);
}

const IART_CTRL: u32 = 0x4000_2508;
const IART_STAT: u32 = 0x4000_2510;
const IART_RX_SIZE: u32 = 0x4000_2524;
const IART_RX_INDEX: u32 = 0x4000_2528;
const STBY_STAT: u32 = 0x4000_2780;
const STBY_WKUP_SOURCE_EN: u32 = 0x4000_2784;

fn set_word(m: &Machine, address: u32, value: u32) {
    m.space("se.mem")
        .unwrap()
        .write(
            u64::from(address),
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .unwrap();
}

#[test]
fn iart_wakeup_is_held_by_an_empty_armed_buffer_and_restored_without_an_event() {
    use rsemu_core::host::chardev::CharDevice;
    let (mut m, reader) = board_with(&STANDBY);
    m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
    assert_eq!(word(&m, IART_RX_INDEX), 0);
    assert_eq!(word(&m, STBY_STAT), 4, "no start bit yet");
    set_word(&m, STBY_STAT, 0);
    assert_eq!(word(&m, STBY_STAT), 4);
    let armed = m.save().unwrap();

    set_word(&m, STBY_WKUP_SOURCE_EN, 0);
    assert_eq!(word(&m, STBY_STAT), 0);
    set_word(&m, STBY_WKUP_SOURCE_EN, 0x100);
    assert_eq!(word(&m, STBY_STAT), 4);
    set_word(&m, IART_RX_SIZE, 0);
    assert_eq!(word(&m, STBY_STAT), 0);
    set_word(&m, IART_RX_SIZE, 1);
    assert_eq!(word(&m, STBY_STAT), 4);
    set_word(&m, IART_CTRL, 4); // clear RUN
    assert_eq!(word(&m, STBY_STAT), 0, "arming alone did not latch an edge");
    m.load(&armed).unwrap();
    assert_eq!(word(&m, STBY_STAT), 4, "live hold restored from IART");
    m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
    assert_eq!(word(&m, 0x2000_1004), 0, "arming or restoring woke the CPU");

    set_word(&m, IART_RX_SIZE, 2);
    reader.write(&[0x5a]);
    m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
    assert_eq!(word(&m, IART_RX_INDEX), 1);
    set_word(&m, STBY_STAT, 0);
    assert_eq!(word(&m, STBY_STAT), 4, "held between two characters");
    set_word(&m, IART_RX_SIZE, 1);
    set_word(&m, STBY_STAT, 0);
    assert_eq!(word(&m, STBY_STAT), 0, "released at RX_INDEX == RX_SIZE");
}

#[test]
fn iart_wakeup_holds_a_latched_start_through_the_last_character() {
    use rsemu_core::host::chardev::CharDevice;
    for buffered in [false, true] {
        let (mut m, reader) = board_with(&STANDBY);
        m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
        if !buffered {
            set_word(&m, IART_CTRL, 0);
            set_word(&m, IART_CTRL, 1);
            assert_eq!(word(&m, STBY_STAT), 0, "idle in single-byte mode");
        }
        reader.write(&[0x5a]);
        // A guest read samples the start bit without advancing to the end.
        m.space("se.mem")
            .unwrap()
            .read(u64::from(IART_STAT), Width::U32, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(word(&m, STBY_STAT), 4);
        set_word(&m, STBY_STAT, 0);
        assert_eq!(word(&m, STBY_STAT), 4, "still receiving");
        let receiving = m.save().unwrap();
        for _ in 0..2 {
            m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
            assert_eq!(word(&m, IART_STAT) & 1, 1, "RX_FULL");
            assert_eq!(word(&m, STBY_STAT), 4, "start bit stays latched");
            set_word(&m, STBY_STAT, 4);
            assert_eq!(word(&m, STBY_STAT), 4, "write one leaves the flag");
            set_word(&m, STBY_STAT, 0);
            assert_eq!(word(&m, STBY_STAT), 0, "RX_FULL no longer holds the flag");
            m.load(&receiving).unwrap();
            set_word(&m, STBY_STAT, 0);
            assert_eq!(word(&m, STBY_STAT), 4, "restored in-flight byte");
        }
    }
}

#[test]
fn iart_wakeup_enable_masks_the_standby_event_but_not_ordinary_wfe() {
    use rsemu_core::host::chardev::CharDevice;
    for deep in [false, true] {
        let mut probe = STANDBY;
        if !deep {
            // Same probe with SCR.SLEEPDEEP clear at both WFEs.
            assert_eq!(&probe[58..62], &[4, 0x21, 0x11, 0x60]);
            probe[58] = 0;
        }
        let (mut m, _) = board_with(&probe);
        m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
        set_word(&m, STBY_WKUP_SOURCE_EN, 0);
        // Restore into a fresh board so no pre-existing wire levels mask
        // a failure to announce the CPU's sleep state.
        let asleep = m.save().unwrap();
        let (mut m, reader) = board_with(&probe);
        m.load(&asleep).unwrap();
        reader.write(&[0x5a]);
        m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
        assert_eq!(word(&m, IART_RX_INDEX), 1);
        assert_eq!(word(&m, STBY_STAT), 0);
        if deep {
            assert_eq!(word(&m, 0x2000_1004), 0, "standby stays asleep");
            set_word(&m, STBY_WKUP_SOURCE_EN, 0x100);
            set_word(&m, IART_RX_INDEX, 0);
            assert_eq!(word(&m, STBY_STAT), 4, "buffer rearmed");
            reader.write(&[0x6b]);
            m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
            assert_eq!(word(&m, 0x2000_100c), 0x6b);
        }
        assert_eq!(word(&m, 0x2000_1010), 0x5ca1_ab1e, "probe finished");
    }
}

#[test]
fn disabled_registers_stay_inaccessible_after_unparking_and_a_warm_reset() {
    const DIS_IP: u32 = 0x4000_2880;
    const PARK: u32 = 0x4000_5594;
    for (bit, reg, other) in [(6, 0x4000_2300, IART_CTRL), (10, IART_CTRL, 0x4000_2300)] {
        let mut m = services(&[]);
        let readable = |m: &Machine, addr| {
            m.space("se.mem")
                .unwrap()
                .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
                .is_ok()
        };
        set_word(&m, PARK, 0);
        assert!(readable(&m, reg));
        let before = m.save().unwrap();
        set_word(&m, DIS_IP, 1 << bit);
        set_word(&m, DIS_IP, 0);
        set_word(&m, PARK, 1 << bit);
        set_word(&m, PARK, 0);
        assert!(!readable(&m, reg));
        assert!(readable(&m, other));
        let after = m.save().unwrap();
        m.load(&before).unwrap();
        assert!(readable(&m, reg));
        m.load(&after).unwrap();
        assert!(!readable(&m, reg));

        // Ordinary accesses signal ADDR_ERR and reset the chip. A warm
        // reset restores CLK_PARK but keeps SYS_DIS_IP.
        let mem = m.space("se.mem").unwrap();
        assert_eq!(
            mem.read(u64::from(reg), Width::U32, MemAttrs::DEFAULT)
                .unwrap(),
            0
        );
        assert_ne!(word(&m, 0x4000_218c) & 1, 0);
        assert_eq!(word(&m, PARK), 0x8004_14d0);
        assert_ne!(word(&m, DIS_IP) & (1 << bit), 0);
        set_word(&m, PARK, 0);
        assert!(!readable(&m, reg));
        assert!(readable(&m, other));
    }
}

#[test]
fn a_plain_reset_wire_starts_low_and_the_first_rising_edge_boots() {
    // A separate register block is the reader's reset latch. Its bit 0
    // powers up low, so a plain wire has no initial transition to deliver.
    const READER: &str = r#"
include "st31h320-chip.machine"
machine "reader" {
  space host { width = 32 }
  object latch "st31.clk" { }
  map host 0 size 0x28 = latch
  instance se = st31h320()
  wire latch.park0 -> se.sec.rst-pin
}
"#;
    let catalog = common::catalog();
    let mut options = catalog.build_options();
    let mut flash = vec![0xff; 0x100];
    flash.extend(service_probe(&[(22, [0; 3])]));
    options.realize.media.insert("st31-flash", flash);
    let mut m =
        rsemu_core::machine::build("reader.machine", READER, catalog.registry(), &options).unwrap();
    m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
    assert_eq!(word(&m, 0x2000_1000), 0, "CPU held in reset");
    assert_eq!(word(&m, 0x4000_2198) & 2, 0, "RST low");
    m.space("host")
        .unwrap()
        .write(0x14, Width::U32, 1, MemAttrs::DEFAULT)
        .unwrap();
    m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
    assert_eq!(word(&m, 0x4000_2198) & 2, 2, "RST high");
    assert_eq!(word(&m, 0x2000_1000), 112, "CPU entered user code");
}

#[test]
fn clock_changes_move_the_cpu_and_cpu_timer_but_leave_clk_and_stable_running() {
    use rsemu_core::clock::Rational;

    const CLK_CTRL: u32 = 0x4000_5580;
    const TIM1: u32 = 0x4000_2000;
    let (mut m, _) = board_with(&[0xfe, 0xe7]); // b .
    let check = |m: &Machine, name: &str, hz| {
        let domain = m.device(name).unwrap().domain().unwrap();
        assert_eq!(
            m.clocks().domain_frequency(domain).unwrap(),
            Rational::integer(hz),
            "{name}"
        );
    };
    let check_domains = |m: &Machine, cpu| {
        for name in ["se.cpuclk", "se.cpu", "se.tim1", "se.nvm", "se.wdt"] {
            check(m, name, cpu);
        }
        check(m, "se.tim2", 7_500_000);
        check(m, "se.tim3", 13_750_000);
        check(m, "se.iart", 7_500_000);
    };
    m.step_until(GlobalTime::from_nanos(10_000)).unwrap();
    for timer in 0..3 {
        let base = TIM1 + 0x80 * timer;
        set_word(&m, base + 0x0c, timer << 8);
        set_word(&m, base + 4, 0xffff);
        set_word(&m, base + 8, 1);
    }
    m.step_until(GlobalTime::from_nanos(20_000)).unwrap();
    check_domains(&m, 26_675_000);
    set_word(&m, CLK_CTRL, 0x100);
    m.step_until(GlobalTime::from_nanos(30_000)).unwrap();
    check_domains(&m, 7_500_000);
    let count = |m: &Machine, i: u32| word(m, TIM1 + 0x80 * i);
    m.scheduler().sync_every_lazy_device().unwrap();
    let before = [count(&m, 0), count(&m, 1), count(&m, 2)];
    let saved = m.save().unwrap();
    set_word(&m, CLK_CTRL, 0x300);
    m.step_until(GlobalTime::from_nanos(40_000)).unwrap();
    check_domains(&m, 15_000_000);
    m.scheduler().sync_every_lazy_device().unwrap();
    let doubled = m.save().unwrap();
    for (i, expected) in [150, 75, 138].into_iter().enumerate() {
        let delta = before[i] - count(&m, i as u32);
        assert!(
            delta.abs_diff(expected) <= 1,
            "TIM{} counted {delta}",
            i + 1
        );
    }
    m.load(&saved).unwrap();
    check_domains(&m, 7_500_000);
    set_word(&m, CLK_CTRL, 0x300);
    m.step_until(GlobalTime::from_nanos(40_000)).unwrap();
    m.scheduler().sync_every_lazy_device().unwrap();
    assert_eq!(m.save().unwrap(), doubled);
    set_word(&m, CLK_CTRL, 0x05);
    m.step_until(GlobalTime::from_nanos(50_000)).unwrap();
    check_domains(&m, 6_875_000);
    set_word(&m, CLK_CTRL, 0x0f);
    m.step_until(GlobalTime::from_nanos(60_000)).unwrap();
    check_domains(&m, 27_500_000);
}

#[test]
fn sram_safe_state_counts_from_the_faulting_load_across_step_boundaries() {
    const SEC_CTRL: u32 = 0x4000_2190;
    const SEC_ICR: u32 = SEC_CTRL - 4;
    const SAFE_STATE: u32 = 1 << 7;
    const RAM_PAR_ERR: u32 = 1 << 11;
    const BOOT_WORD: u32 = 0x2000_0070;

    // Leave SEC untouched for 1,000 NOPs, then LDR from an unwritten
    // word. The synthetic NMI handler spins until SEC holds the chip.
    let mut code = 0xbf00u16.to_le_bytes().repeat(1000);
    for value in [0x6801_4801u32, 0xbf00_e7fe, 0x2000_1000] {
        code.extend(value.to_le_bytes());
    }
    let run = |split: bool| {
        let (mut m, _) = board_with(&code);
        set_word(&m, SEC_CTRL, SAFE_STATE);
        if split {
            m.step_until(GlobalTime::from_nanos(50_000)).unwrap();
            m.scheduler().sync_every_lazy_device().unwrap();
            assert_eq!(word(&m, SEC_ICR), 0);
        }
        // At 26.675 MHz, 8192 cycles take about 307 us. The load
        // itself is about 75 us into the run, so reset is still pending.
        m.step_until(GlobalTime::from_nanos(310_000)).unwrap();
        m.scheduler().sync_every_lazy_device().unwrap();
        assert_eq!(word(&m, SEC_ICR), RAM_PAR_ERR);
        assert_eq!(word(&m, BOOT_WORD), 0xb5);
        let sec = m.device("se.sec").unwrap();
        let domain = sec.domain().unwrap();
        let deadline = sec.device().next_event_tick().unwrap();
        let at = |tick| m.clocks().global_time_of_tick(domain, tick).unwrap();
        let before = at(deadline - 1);
        let after = at(deadline + 1);
        assert!(after < GlobalTime::from_nanos(385_000));
        m.step_until(before).unwrap();
        assert_eq!(word(&m, BOOT_WORD), 0xb5);
        m.step_until(after).unwrap();
        assert_eq!(word(&m, BOOT_WORD), 0);
        assert_eq!(word(&m, SEC_ICR), RAM_PAR_ERR);
        deadline
    };
    assert_eq!(run(false), run(true));
}

#[test]
fn sysinfo_pulls_share_the_io0_net_with_the_card_output() {
    let source = format!(
        r#"{}
        machine "contacts" {{
            instance se = st31h320(link = "")
            wire se.sysinfo.io0-pullup -> se.iart.io0-in {{ pull = "none" }}
            wire se.sysinfo.io0-pulldown -> se.iart.io0-in
            wire se.iart.io0-out -> se.iart.io0-in
            wire se.sysinfo.clk-pulldown -> se.iart.clk-pad {{ pull = "none" }}
        }}"#,
        include_str!("../machines/st31h320-chip.machine")
    );
    let catalog = common::catalog();
    let mut flash = vec![0xff; 0x100];
    flash.extend(service_probe(&[]));
    let options = catalog.build_options().with_media("st31-flash", flash);
    let mut m =
        rsemu_core::machine::build("contacts.machine", &source, catalog.registry(), &options)
            .unwrap();
    use rsemu_core::wire::Drive;
    let clk = || {
        m.nets().iter().find_map(|net| {
            let pin = net
                .sources()
                .iter()
                .find(|pin| pin.port == "clk-pulldown")?;
            net.wire().drive_of(pin.id)
        })
    };
    const PAD: u32 = 0x4000_288c;
    const IO: u32 = 0x4000_2500;
    const PARK: u32 = 0x4000_5594;
    const ENABLE: u32 = 0x4000_2194;
    set_word(&m, PARK, 0);
    assert_eq!(word(&m, PAD), 0x21);
    assert_eq!(word(&m, IO) & 1, 1);
    assert_eq!(clk(), Some(Drive::WeakLow));
    set_word(&m, PAD, 2);
    assert_eq!(clk(), Some(Drive::HiZ));
    assert_eq!(word(&m, IO) & 5, 0);
    let save = m.save().unwrap();
    set_word(&m, PAD, 1);
    assert_eq!(word(&m, IO) & 5, 1);
    set_word(&m, ENABLE, 4);
    set_word(&m, IO, 0);
    assert_eq!(word(&m, IO) & 5, 0);
    set_word(&m, IO, 1);
    assert_eq!(word(&m, IO) & 5, 1);
    m.load(&save).unwrap();
    assert_eq!(word(&m, IO) & 5, 0);
    set_word(&m, 0x4000_2190, 1 << 8);
    set_word(&m, PARK, 0);
    assert_eq!(word(&m, PAD), 0x21);
    assert_eq!(word(&m, IO) & 1, 1);
}

#[test]
fn slot_18_sleeps_until_a_matching_flash_status_even_across_restore() {
    let mut m = services(&[(18, [0x20, 0, 0]), (22, [0; 3])]);
    let parked = |m: &Machine| m.device("se.cpu").unwrap().device().run_parked().is_some();
    assert!(parked(&m), "the status wait should have executed WFE");
    assert_eq!(word(&m, 0x2000_1004), 0);
    let before = m.save().unwrap();
    for _ in 0..2 {
        m.run_quantum().unwrap();
        assert!(parked(&m));
        assert_eq!(word(&m, 0x2000_1004), 0);
        set_word(&m, 0x4000_2410, 0x20); // scan done
        m.run_quantum().unwrap();
        assert_eq!(word(&m, 0x2000_1004), 112);
        m.load(&before).unwrap();
    }
}
