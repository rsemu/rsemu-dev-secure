//! Clock selection, expiry and snapshot behavior of the live watchdog.

use super::*;
use rsemu_core::clock::Rational;

const WDT: u32 = 0x4000_2b00;
const LOAD: u32 = WDT + 4;
const CTRL: u32 = WDT + 8;
const CONFIG: u32 = WDT + 0xc;
const STABLE: u32 = 1 << 8;
const CLK_CTRL: u32 = 0x4000_5580;

fn start(m: &Machine, config: u32, load: u32) {
    set_word(m, CTRL, 2);
    set_word(m, CONFIG, config);
    set_word(m, LOAD, load);
    set_word(m, CTRL, 1);
}

fn rate(m: &Machine) -> Rational {
    let domain = m.device("se.wdt").unwrap().domain().unwrap();
    m.clocks().domain_frequency(domain).unwrap()
}

fn count_at(m: &mut Machine, ns: u64) -> u32 {
    m.step_until(GlobalTime::from_nanos(ns)).unwrap();
    m.scheduler().sync_every_lazy_device().unwrap();
    word(m, WDT)
}

#[test]
fn restoring_standby_keeps_the_watchdog_frozen_until_wake() {
    use rsemu_core::host::chardev::CharDevice;

    let mut probe = STANDBY;
    probe[4..6].copy_from_slice(&[0, 0xbf]); // nop instead of the WDT_STOP store
    let (mut m, reader) = board_with(&probe);
    let before = count_at(&mut m, 50_000);
    assert!((1..0xffff).contains(&before));
    assert_eq!(word(&m, WDT + 0x10), 1);
    let asleep = m.save().unwrap();
    // First restore into standby (no input transition), then into a running CPU.
    for _ in 0..2 {
        m.load(&asleep).unwrap();
        m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
        m.scheduler().sync_every_lazy_device().unwrap();
        assert_eq!(word(&m, WDT), before);
        assert_eq!(word(&m, 0x2000_1004), 0);
        reader.write(&[0x5a]);
        m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
        m.scheduler().sync_every_lazy_device().unwrap();
        assert_ne!(word(&m, 0x2000_1004), 0);
        assert!((1..before).contains(&word(&m, WDT)));
    }
}

#[test]
fn stable_tracks_half_autorun_across_dividers_source_changes_and_restore() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]); // b .
    count_at(&mut m, 10_000);
    start(&m, STABLE, 0xffff);
    count_at(&mut m, 20_000);
    assert_eq!(rate(&m), Rational::integer(13_750_000));
    let saved = m.save().unwrap();
    let run = |m: &mut Machine| {
        let mut before = word(m, WDT);
        set_word(m, CONFIG, 0); // ignored while running
        assert_eq!(word(m, CONFIG), STABLE);
        for (i, ctrl) in [0x100, 0x300, 0x05, 0x0f].into_iter().enumerate() {
            set_word(m, CLK_CTRL, ctrl);
            let after = count_at(m, 40_000 + 20_000 * i as u64);
            assert_eq!(rate(m), Rational::integer(13_750_000));
            assert!((before - after).abs_diff(275) <= 1, "{before} -> {after}");
            before = after;
        }
        start(m, 0, 0xffff);
        set_word(m, CLK_CTRL, 0x100);
        let count = count_at(m, 120_000);
        assert_eq!(rate(m), Rational::integer(7_500_000));
        assert!((0xffff - count).abs_diff(150) <= 1);
        m.save().unwrap()
    };
    let first = run(&mut m);
    m.load(&saved).unwrap();
    assert_eq!(m.save().unwrap(), saved);
    assert_eq!(run(&mut m), first);
}

#[test]
fn stable_expiry_reports_the_error_and_restarts_on_cpu_time() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]);
    const SEC_ICR: u32 = 0x4000_218c;
    const WDG_ERR: u32 = 1 << 8;
    count_at(&mut m, 10_000);
    set_word(&m, CLK_CTRL, 0x100);
    start(&m, STABLE, 275); // 20 microseconds
    let left = count_at(&mut m, 29_000);
    assert!(left.abs_diff(14) <= 1, "remaining {left}");
    assert_eq!(word(&m, SEC_ICR) & WDG_ERR, 0);
    count_at(&mut m, 40_000);
    assert_eq!(word(&m, SEC_ICR) & WDG_ERR, WDG_ERR);
    assert_eq!(word(&m, CONFIG), 0);
    let cpu = m.device("se.cpu").unwrap().domain().unwrap();
    assert_eq!(rate(&m), m.clocks().domain_frequency(cpu).unwrap());
}

#[test]
fn loading_the_old_fixed_clock_wiring_keeps_the_count_and_selects_stable() {
    // The old chip template used an unlinked watchdog on the CPU clock.
    let chip = include_str!("../../machines/st31h320-chip.machine");
    let wdt = chip
        .lines()
        .find(|line| line.contains(r#""st31.wdt""#))
        .unwrap();
    let old_chip = chip.replace(wdt, &wdt.replace(", clk-gen = clkgen", ""));
    let source = format!("{old_chip}\nmachine \"legacy\" {{ instance se = st31h320() }}");
    let catalog = common::catalog();
    let mut options = catalog.build_options();
    let mut flash = vec![0xff; 0x100];
    flash.extend([0xfe, 0xe7]); // b .
    options.realize.media.insert("st31-flash", flash);
    let mut old =
        rsemu_core::machine::build("legacy.machine", &source, catalog.registry(), &options)
            .unwrap();
    count_at(&mut old, 10_000);
    set_word(&old, CLK_CTRL, 0x100);
    start(&old, STABLE, 0xffff);
    // Run an odd number of ticks so the old clock has half a count left.
    let id = old.device("se.wdt").unwrap().domain().unwrap();
    let initial = old.clocks().ticks(id).unwrap();
    let before = count_at(&mut old, 30_133);
    assert_eq!(old.clocks().ticks(id).unwrap() - initial, 151);
    assert_eq!(rate(&old), Rational::integer(7_500_000));
    assert_eq!(0xffff - before, 75);
    let saved = old.save().unwrap();

    let (mut m, _) = board_with(&[0xfe, 0xe7]);
    m.load(&saved).unwrap();
    assert_eq!(word(&m, WDT), before);
    let id = m.device("se.wdt").unwrap().domain().unwrap();
    let initial = m.clocks().ticks(id).unwrap();
    let after = count_at(&mut m, 50_133);
    assert_eq!(rate(&m), Rational::integer(13_750_000));
    assert!((before - after).abs_diff(275) <= 1);
    assert_eq!(
        u64::from(before - after),
        m.clocks().ticks(id).unwrap() - initial
    );
}

#[test]
fn consecutive_loads_do_not_carry_a_pending_stable_clock_into_cpu_mode() {
    let (mut m, _) = board_with(&[0xfe, 0xe7]);
    count_at(&mut m, 10_000);
    set_word(&m, CLK_CTRL, 0x0f);
    count_at(&mut m, 20_000);
    let cpu = m.save().unwrap();
    start(&m, STABLE, 0xffff);
    count_at(&mut m, 30_000);
    let stable = m.save().unwrap();
    m.load(&stable).unwrap();
    m.load(&cpu).unwrap();
    assert_eq!(rate(&m), Rational::integer(27_500_000));
    let before = word(&m, WDT);
    let after = count_at(&mut m, 40_000);
    assert_eq!(rate(&m), Rational::integer(27_500_000));
    assert!((before - after).abs_diff(550) <= 1);
}

#[test]
fn step_reload_needs_an_accepted_update_and_both_reload_bits() {
    const SEC_ICR: u32 = 0x4000_218c;
    const SEC_CTRL: u32 = 0x4000_2190;
    const STEP: u32 = 0x4000_21ac;
    const CLEAR_EN: u32 = STEP + 4;
    const STEP_ERR: u32 = 1 << 27;
    const RELOAD: u32 = 1;
    const BY_STEP: u32 = 2;
    const PERIOD: u32 = 0x4000;
    for config in [
        0,
        RELOAD,
        BY_STEP,
        RELOAD | BY_STEP,
        STABLE | RELOAD | BY_STEP,
    ] {
        let (mut m, _) = board_with(&[0xfe, 0xe7]); // b .
        count_at(&mut m, 10_000);
        set_word(&m, SEC_CTRL, 1); // NMI on a wrong step, keeping the live counter
        start(&m, config, PERIOD);
        let reload = config & (RELOAD | BY_STEP) == RELOAD | BY_STEP;
        assert_eq!(word(&m, STEP), 0x7ff);

        // Both an increment and an armed clear pulse the STEP wire.
        for (ns, expected) in [(30_000, 0xfff), (50_000, 0)] {
            let before = count_at(&mut m, ns);
            assert!((1..PERIOD).contains(&before));
            if expected == 0 {
                set_word(&m, CLEAR_EN, 1);
                assert_eq!(word(&m, WDT), before, "arming alone");
            }
            set_word(&m, STEP, 0xfff);
            assert_eq!(word(&m, STEP), expected);
            assert_eq!(word(&m, SEC_ICR) & STEP_ERR, 0);
            assert_eq!(word(&m, WDT), if reload { PERIOD } else { before });
        }
        let before = count_at(&mut m, 70_000);
        set_word(&m, STEP, 2); // from zero only 1 is accepted
        assert_eq!(word(&m, STEP), 0);
        assert_eq!(word(&m, SEC_ICR) & STEP_ERR, STEP_ERR);
        assert_eq!(word(&m, WDT), before, "rejected step");
    }
}
