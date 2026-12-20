//! ST31 power save while a timed engine is busy.

use super::*;

const CLK_PWR_SAVE: u32 = 0x4000_5590;
const CLK_PARK: u32 = 0x4000_5594;
const AES_CTRL: u32 = 0x4000_238c;
const EDES_CTRL: u32 = 0x4000_2628;
const AES: u32 = 1 << 7;
const EDES: u32 = 1 << 12;
const RESULTS: u32 = 0x2000_1000;

fn gated(m: &Machine, name: &str) -> bool {
    let id = m.device(name).unwrap().domain().unwrap();
    m.clocks().is_gated(id).unwrap()
}

fn ticks(m: &Machine, name: &str) -> u64 {
    let id = m.device(name).unwrap().domain().unwrap();
    m.clocks().ticks(id).unwrap()
}

fn step(m: &mut Machine, ns: u64) {
    m.step_until(GlobalTime::from_nanos(ns)).unwrap();
    m.scheduler().sync_every_lazy_device().unwrap();
}

#[test]
fn the_instruction_after_launch_waits_for_the_selected_engine() {
    for (ctrl, op, event, mask, done) in [(AES_CTRL, 5, 128, AES, 0), (EDES_CTRL, 3, 1, EDES, 2)] {
        for (enabled, wake) in [(false, false), (true, false), (true, true)] {
            let mut code = Vec::new();
            let wait = if wake { 0xbf20 } else { 0xbf00 }; // WFE or NOP
            for insn in [
                0x4804u16,
                0x4a05, // r0 = CTRL, r2 = RESULTS
                0x2100 | op,
                0x6041, // launch
                0x6881,
                0x6011, // sample STAT immediately
                wait,
                0x2355,
                0x6053,
                0xe7fe, // set marker and spin
            ] {
                code.extend(insn.to_le_bytes());
            }
            code.extend(ctrl.to_le_bytes());
            code.extend(RESULTS.to_le_bytes());
            let (mut m, _) = board_with(&code);
            set_word(&m, CLK_PARK, 0);
            set_word(
                &m,
                CLK_PWR_SAVE,
                if enabled { mask } else { (AES | EDES) ^ mask },
            );
            set_word(&m, ctrl, if wake { event } else { 0 });
            step(&mut m, 5_000);
            assert_eq!(word(&m, ctrl + 8), 1);
            assert_eq!(gated(&m, "se.cpu"), enabled);
            assert_eq!(word(&m, RESULTS + 4), if enabled { 0 } else { 0x55 });
            let busy = m.save().unwrap();
            let (mut other, _) = board_with(&code);
            other.load(&busy).unwrap();
            assert_eq!(gated(&other, "se.cpu"), enabled);
            assert_eq!(other.save().unwrap(), busy);
            for board in [&mut m, &mut other] {
                step(board, 40_000);
                assert!(!gated(board, "se.cpu"));
                assert_eq!(word(board, ctrl + 8), done);
                assert_eq!(word(board, RESULTS), if enabled { done } else { 1 });
                assert_eq!(word(board, RESULTS + 4), 0x55);
            }
            assert_eq!(other.save().unwrap(), m.save().unwrap());
        }
    }
}

const WDT: u32 = 0x4000_2b00;
const TIM1: u32 = 0x4000_2000;
const TIM2: u32 = TIM1 + 0x80;
const TIM3: u32 = TIM2 + 0x80;

#[test]
fn cpu_counters_pause_while_clk_stable_and_the_iart_advance() {
    use rsemu_core::host::chardev::CharDevice;
    for stable in [false, true] {
        let (mut m, reader) = board_with(&[0xfe, 0xe7]); // b .
        step(&mut m, 10_000);
        set_word(&m, CLK_PARK, 0);
        set_word(&m, CLK_PWR_SAVE, AES);
        for i in 0..3 {
            let base = TIM1 + 0x80 * i;
            set_word(&m, base + 0xc, i << 8);
            set_word(&m, base + 4, 0xffff);
            set_word(&m, base + 8, 1);
        }
        set_word(&m, WDT + 8, 2);
        set_word(&m, WDT + 0xc, u32::from(stable) << 8);
        set_word(&m, WDT + 8, 1);
        set_word(&m, IART_CTRL, 0x21); // RUN, half ETU
        step(&mut m, 20_000);
        let idle = m.save().unwrap();
        set_word(&m, AES_CTRL + 4, 5);
        step(&mut m, 21_000);
        let cpu = ticks(&m, "se.cpu");
        let before = [TIM1, TIM2, TIM3, WDT].map(|base| word(&m, base));
        assert!(!gated(&m, "se.aes"));
        assert!(!gated(&m, "se.iart"));
        assert_eq!(word(&m, AES_CTRL + 8), 1);
        reader.write(&[0x5a]);
        step(&mut m, 22_000);
        let busy = m.save().unwrap();
        let run = |m: &mut Machine| {
            assert!(gated(m, "se.cpu"));
            assert_eq!(gated(m, "se.wdt"), !stable);
            step(m, 31_000);
            assert_eq!(word(m, IART_STAT) & 1, 1, "RX_FULL");
            assert_eq!(word(m, IART_CTRL + 0x14), 0x5a);
            assert_eq!(ticks(m, "se.cpu"), cpu);
            assert_eq!(word(m, AES_CTRL + 8), 1);
            for ((base, value), expected) in [TIM1, TIM2, TIM3, WDT].into_iter().zip(before).zip([
                0,
                75,
                138,
                if stable { 138 } else { 0 },
            ]) {
                let elapsed = value - word(m, base);
                if expected == 0 {
                    assert_eq!(elapsed, 0, "at {base:#x}");
                } else {
                    assert!(
                        elapsed.abs_diff(expected) <= 1,
                        "at {base:#x} elapsed {elapsed}"
                    );
                }
            }
            step(m, 60_000);
            assert!(ticks(m, "se.cpu") > cpu);
            assert_eq!(word(m, AES_CTRL + 8), 0);
            assert!(word(m, TIM1) < before[0]);
            assert!(word(m, WDT) < before[3]);
            m.save().unwrap()
        };
        let awake = run(&mut m);
        m.load(&busy).unwrap();
        assert_eq!(m.save().unwrap(), busy);
        assert_eq!(run(&mut m), awake);
        m.load(&busy).unwrap();
        m.load(&idle).unwrap();
        assert!(!gated(&m, "se.cpu"));
        assert_eq!(m.save().unwrap(), idle);
    }
}

#[test]
fn overlap_mask_changes_and_abort_release_only_the_last_hold() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]); // b .
    step(&mut m, 10_000);
    set_word(&m, CLK_PARK, 0);
    set_word(&m, CLK_PWR_SAVE, AES | EDES);
    set_word(&m, AES_CTRL + 4, 5);
    set_word(&m, EDES_CTRL + 4, 3);
    step(&mut m, 11_000);
    assert!(gated(&m, "se.cpu"));
    set_word(&m, EDES_CTRL, 8); // SOFTCLR
    step(&mut m, 12_000);
    assert_eq!(word(&m, EDES_CTRL + 8), 0);
    assert!(gated(&m, "se.cpu"));
    set_word(&m, CLK_PWR_SAVE, EDES);
    step(&mut m, 13_000);
    assert!(!gated(&m, "se.cpu"));
    set_word(&m, CLK_PWR_SAVE, AES);
    step(&mut m, 14_000);
    assert!(gated(&m, "se.cpu"));
    assert!(gated(&m, "se.tim1"));
    set_word(&m, TIM1 + 0xc, 1 << 8);
    step(&mut m, 15_000);
    assert!(!gated(&m, "se.tim1"));
    set_word(&m, AES_CTRL, 4); // SOFTCLR
    step(&mut m, 16_000);
    assert!(!gated(&m, "se.cpu"));
}

#[test]
fn a_clk_timer_irq_remains_pending_until_completion_across_restore() {
    let mut code = vec![1, 0x48, 0x40, 0x21, 1, 0x60, 0xfe, 0xe7]; // enable IRQ6, spin
    code.extend(0xe000_e100u32.to_le_bytes());
    code.resize(0x100, 0);
    for op in [
        0x4803u16, 0x2100, 0x6141, // clear TIM2.FLAG
        0x4803, 0x6801, 0x4803, 0x6001, 0x4770, // record AES_STAT, bx lr
    ] {
        code.extend(op.to_le_bytes());
    }
    for addr in [TIM2, AES_CTRL + 8, RESULTS] {
        code.extend(addr.to_le_bytes());
    }
    let mut vectors = rsemu_dev_secure::st31::rom::synthetic();
    vectors[88..92].copy_from_slice(&0x0010_0201u32.to_le_bytes());
    let (mut m, _) = board_with_images(&code, [("st31-rom", vectors)]);
    step(&mut m, 10_000);
    set_word(&m, RESULTS, 0xffff);
    set_word(&m, CLK_PARK, 0);
    set_word(&m, CLK_PWR_SAVE, AES);
    set_word(&m, TIM2 + 0x0c, 1 << 8);
    set_word(&m, TIM2 + 0x1c, 1);
    set_word(&m, TIM2 + 4, 50);
    set_word(&m, TIM2 + 8, 1);
    set_word(&m, AES_CTRL + 4, 5);
    step(&mut m, 20_000);
    assert!(gated(&m, "se.cpu"));
    assert_eq!(word(&m, TIM2 + 0x14), 1);
    assert_eq!(word(&m, RESULTS), 0xffff);
    let pending = m.save().unwrap();
    for _ in 0..2 {
        step(&mut m, 50_000);
        assert_eq!(word(&m, TIM2 + 0x14), 0);
        assert_eq!(word(&m, RESULTS), 0, "handler ran after BUSY cleared");
        m.load(&pending).unwrap();
    }
}

#[test]
fn software_reset_cancels_the_hold_and_both_operations() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]);
    step(&mut m, 10_000);
    set_word(&m, CLK_PARK, 0);
    set_word(&m, CLK_PWR_SAVE, AES | EDES);
    set_word(&m, AES_CTRL + 4, 5);
    set_word(&m, EDES_CTRL + 4, 3);
    step(&mut m, 11_000);
    assert!(gated(&m, "se.cpu"));
    set_word(&m, 0x4000_2190, 1 << 8); // SEC_CTRL.SW_RST_REQ
    step(&mut m, 13_000);
    assert_eq!(word(&m, CLK_PWR_SAVE), 0);
    set_word(&m, CLK_PARK, 0);
    assert!(!gated(&m, "se.cpu"));
    assert!(!gated(&m, "se.tim1"));
    assert!(!gated(&m, "se.wdt"));
    assert_eq!(word(&m, AES_CTRL + 8), 0);
    assert_eq!(word(&m, EDES_CTRL + 8), 0);
}

#[test]
fn the_last_deadline_releases_the_clock_even_if_the_cpu_rate_changes() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]);
    step(&mut m, 10_000);
    set_word(&m, CLK_PARK, 0);
    set_word(&m, CLK_PWR_SAVE, AES | EDES);
    set_word(&m, AES_CTRL + 4, 5);
    set_word(&m, EDES_CTRL + 4, 3);
    step(&mut m, 11_000);
    let paused = ticks(&m, "se.cpu");
    set_word(&m, 0x4000_5580, 1 << 8); // CLK_CTRL.EXT_CLK_EN
    step(&mut m, 13_000);
    let deadline = |name, delta: i64| {
        let engine = m.device(name).unwrap();
        let end = engine.device().next_event_tick().unwrap();
        m.clocks()
            .global_time_of_tick(
                engine.domain().unwrap(),
                end.checked_add_signed(delta).unwrap(),
            )
            .unwrap()
    };
    let first = deadline("se.edes", 1);
    let before = deadline("se.aes", -1);
    let after = deadline("se.aes", 8);
    assert!(first < before);
    m.step_until(first).unwrap();
    assert_eq!(word(&m, EDES_CTRL + 8), 2);
    assert_eq!(word(&m, AES_CTRL + 8), 1);
    assert!(gated(&m, "se.cpu"));
    m.step_until(before).unwrap();
    assert_eq!(ticks(&m, "se.cpu"), paused);
    assert!(gated(&m, "se.cpu"));
    m.step_until(after).unwrap();
    assert!(!gated(&m, "se.cpu"));
    assert_eq!(word(&m, AES_CTRL + 8), 0);
    assert!((7..=10).contains(&(ticks(&m, "se.cpu") - paused)));
}
