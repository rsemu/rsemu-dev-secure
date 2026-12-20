//! Synthetic NESCRYPT register, timing and wake-up probes.

use super::*;
use rsemu_core::clock::Rational;

const CTRL1: u32 = 0x4000_2300;
const CTRL2: u32 = CTRL1 + 4;
const STAT: u32 = CTRL1 + 8;
const SIZE: u32 = CTRL1 + 0x10;
const COUNT: u32 = CTRL1 + 0x24;
const BUSY: u32 = 1 << 7;
const DONE: u32 = 1 << 2;
const CLK_CTRL: u32 = 0x4000_5580;
const NES_CLK_CTRL: u32 = 0x4000_5584;
const CLK_PWR_SAVE: u32 = 0x4000_5590;
const CLK_PARK: u32 = 0x4000_5594;
const PS_NES: u32 = 1 << 6;
const RESULTS: u32 = 0x2000_1000;

fn step(m: &mut Machine, ns: u64) {
    m.step_until(GlobalTime::from_nanos(ns)).unwrap();
    m.scheduler().sync_every_lazy_device().unwrap();
}

fn rate(m: &Machine, name: &str) -> Rational {
    let id = m.device(name).unwrap().domain().unwrap();
    m.clocks().domain_frequency(id).unwrap()
}

fn deadline(m: &Machine, ticks: u64) -> (GlobalTime, GlobalTime) {
    let engine = m.device("se.nescrypt").unwrap().device();
    let root = engine.lazy_domain().unwrap();
    let end = engine.next_event_tick().unwrap();
    assert_eq!(end - engine.current_tick(), ticks);
    let at = |tick| m.clocks().global_time_of_tick(root, tick).unwrap();
    (at(end - 1), at(end + 1))
}

#[test]
fn nes_clock_controls_the_deadline_and_the_cpu_recovers_its_programmed_rate() {
    for (setting, ticks) in [(0x111, 5346), (0x10f, 519), (0x00f, 371), (0x03f, 407)] {
        let (mut m, _) = board_with(&[0xfe, 0xe7]); // b .
        set_word(&m, CLK_PARK, 0);
        set_word(&m, CLK_CTRL, 0xf);
        set_word(&m, NES_CLK_CTRL, setting);
        set_word(&m, SIZE, 31);
        set_word(&m, COUNT, 0xff);
        step(&mut m, 10_000);
        set_word(&m, CTRL2, 0x70); // 1,037 clocks
        let (before, after) = deadline(&m, ticks);
        m.step_until(before).unwrap();
        assert_eq!(word(&m, STAT), BUSY);
        assert_eq!(word(&m, COUNT), 0xff);
        assert_eq!(word(&m, CLK_CTRL), 0xf);
        assert_eq!(rate(&m, "se.cpu"), Rational::integer(5_500_000));
        assert_eq!(rate(&m, "se.tim1"), rate(&m, "se.cpu"));
        assert_eq!(rate(&m, "se.iart"), Rational::integer(7_500_000));
        m.step_until(after).unwrap();
        assert_eq!(word(&m, STAT), DONE);
        assert_eq!(word(&m, COUNT), 0);
        assert_eq!(rate(&m, "se.cpu"), Rational::integer(27_500_000));
        set_word(&m, CTRL2, 0x55);
        assert_eq!(word(&m, STAT), DONE, "unsupported opcode");
        assert_eq!(word(&m, COUNT), 0);
    }
}

#[test]
fn a_guest_sees_busy_before_wfe_or_waits_for_hardware_power_save() {
    for pause in [false, true] {
        let wait = if pause { 0xbf00 } else { 0xbf20 }; // nop or WFE
        let mut code = Vec::new();
        for op in [
            0x4804u16, 0x4a05, // r0 = CTRL1, r2 = RESULTS
            0x2170, 0x6041, // launch
            0x6881, 0x6011, // sample STAT immediately
            wait, 0x6881, 0x6051, 0xe7fe, // sample again and spin
        ] {
            code.extend(op.to_le_bytes());
        }
        code.extend(CTRL1.to_le_bytes());
        code.extend(RESULTS.to_le_bytes());
        let (mut m, _) = board_with(&code);
        set_word(&m, CLK_PARK, 0);
        set_word(&m, CLK_PWR_SAVE, if pause { PS_NES } else { 0 });
        set_word(&m, CTRL1, if pause { 0 } else { 8 });
        set_word(&m, SIZE, 31);
        step(&mut m, 30_000);
        assert_eq!(word(&m, STAT), BUSY);
        assert_eq!(word(&m, RESULTS), if pause { 0 } else { BUSY });
        assert_eq!(word(&m, RESULTS + 4), 0);
        let busy = m.save().unwrap();
        let (mut other, _) = board_with(&code);
        other.load(&busy).unwrap();
        assert_eq!(other.save().unwrap(), busy);
        for board in [&mut m, &mut other] {
            for name in ["se.cpu", "se.wdt", "se.tim1"] {
                let id = board.device(name).unwrap().domain().unwrap();
                assert_eq!(board.clocks().is_gated(id).unwrap(), pause, "{name}");
            }
            step(board, 250_000);
            assert_eq!(word(board, RESULTS), if pause { DONE } else { BUSY });
            assert_eq!(word(board, RESULTS + 4), DONE);
            assert_eq!(word(board, COUNT), 1);
        }
        assert_eq!(m.save().unwrap(), other.save().unwrap());
    }
}

#[test]
fn pointer_writes_prepare_the_next_command_without_changing_the_first() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]); // b .
    set_word(&m, CLK_PARK, 0);
    step(&mut m, 10_000);
    let pointers = [CTRL1 + 0x14, CTRL1 + 0x18, CTRL1 + 0x1c, CTRL1 + 0x20];
    for (addr, initial) in pointers.into_iter().zip(1..=4) {
        set_word(&m, addr, initial);
    }
    let first = 0x4100_0040;
    let next = 0x4100_0080;
    set_word(&m, first, 0x7b);
    set_word(&m, next, 0x44);
    set_word(&m, CTRL2, 0x70); // zero inputs
    step(&mut m, 12_000);
    for (addr, value) in pointers.into_iter().zip(5..=8) {
        set_word(&m, addr, value);
    }
    // Ignore all other writes during BUSY.
    for (addr, value) in [(SIZE, 5), (COUNT, 9), (CTRL1, 4), (CTRL2, 0x71)] {
        set_word(&m, addr, value);
    }
    assert_eq!(word(&m, STAT), BUSY);
    assert_eq!(word(&m, CTRL1), 0);
    assert_eq!(word(&m, CTRL2), 0x70);
    assert_eq!(word(&m, COUNT), 0);
    assert_eq!(word(&m, SIZE), 0);
    assert_eq!(word(&m, first), 0x7b);
    let halfway = m.save().unwrap();
    for _ in 0..2 {
        step(&mut m, 20_000);
        assert_eq!(word(&m, first), 0);
        assert_eq!(word(&m, next), 0x44);
        assert_eq!(word(&m, COUNT), 1);
        assert_eq!(word(&m, STAT), DONE);
        assert_eq!(pointers.map(|addr| word(&m, addr)), [5, 6, 7, 8]);
        set_word(&m, CTRL2, 0x70);
        assert_eq!(word(&m, STAT), BUSY);
        step(&mut m, 30_000);
        assert_eq!(word(&m, next), 0);
        assert_eq!(word(&m, COUNT), 2);
        m.load(&halfway).unwrap();
    }
}

#[test]
fn irq8_is_asserted_on_completion_and_acknowledged_by_the_handler() {
    use rsemu_core::wire::Level;

    let mut code = Vec::new();
    for op in [
        0x4802u16, 0x2180, 0x0049, 0x6001, // enable IRQ8
        0xe7fe, 0xbf00, // spin
    ] {
        code.extend(op.to_le_bytes());
    }
    code.extend(0xe000_e100u32.to_le_bytes());
    code.resize(0x100, 0);
    for op in [
        0x4802u16, 0x6801, 0x4802, 0x6001, // read and record STAT
        0x4770, 0xbf00, // bx lr
    ] {
        code.extend(op.to_le_bytes());
    }
    code.extend(STAT.to_le_bytes());
    code.extend(RESULTS.to_le_bytes());
    let mut rom = rsemu_dev_secure::st31::rom::synthetic();
    rom[96..100].copy_from_slice(&0x0010_0201u32.to_le_bytes());
    let (mut m, _) = board_with_images(&code, [("st31-rom", rom)]);
    let irq = |m: &Machine| {
        m.nets()
            .iter()
            .find_map(|net| {
                let pin = net
                    .sources()
                    .iter()
                    .find(|p| p.port == "irq" && m.devices()[p.device].path() == "se.nescrypt")?;
                net.wire().level_of(pin.id)
            })
            .unwrap()
    };
    set_word(&m, CLK_PARK, 0);
    set_word(&m, CTRL1, 4); // IRQ_EN
    step(&mut m, 10_000);
    set_word(&m, CTRL2, 0x70);
    let (before, after) = deadline(&m, 232);
    m.step_until(before).unwrap();
    assert_eq!(irq(&m), Level::Low);
    m.step_until(after).unwrap();
    assert_eq!(word(&m, STAT), DONE); // debugger reads do not acknowledge
    assert_eq!(irq(&m), Level::High);
    let pending = m.save().unwrap();
    for _ in 0..2 {
        assert_eq!(irq(&m), Level::High);
        step(&mut m, 35_000);
        assert_eq!(irq(&m), Level::Low);
        assert_eq!(word(&m, RESULTS), DONE);
        assert_eq!(word(&m, STAT), DONE);
        m.load(&pending).unwrap();
    }
}

#[test]
fn soft_clear_and_reset_abort_without_a_late_completion() {
    for reset in [false, true] {
        let (mut m, _) = board_with(&[0xfe, 0xe7]);
        set_word(&m, CLK_PARK, 0);
        set_word(&m, CLK_PWR_SAVE, PS_NES);
        step(&mut m, 10_000);
        set_word(&m, CTRL2, 0x70);
        step(&mut m, 12_000);
        let cpu = m.device("se.cpu").unwrap().domain().unwrap();
        assert!(m.clocks().is_gated(cpu).unwrap());
        if reset {
            set_word(&m, 0x4000_2190, 1 << 8); // SEC_CTRL.SW_RST_REQ
        } else {
            set_word(&m, CTRL1, 2);
        }
        step(&mut m, 15_000);
        assert!(!m.clocks().is_gated(cpu).unwrap());
        set_word(&m, CLK_PARK, 0);
        step(&mut m, 25_000);
        assert_eq!(word(&m, STAT), 0);
        assert_eq!(word(&m, COUNT), 0);
        assert_eq!(word(&m, CTRL1), 0);
    }
}
