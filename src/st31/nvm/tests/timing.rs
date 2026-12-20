//! Timing checks independent of the synthetic service table.

use super::*;
use rsemu_core::machine::Catalog;
use rsemu_core::state::{MachineShape, StateReader, StateWriter};
use rsemu_core::wire::Level;

fn clocked(hz: u64, props: &Props) -> Nvm {
    let n = Nvm::new(props).unwrap();
    n.shared.timing.set_rate(Rational::integer(hz), None);
    n.shared.clock.set_clocked(true);
    n
}

fn status(n: &Nvm, attrs: MemAttrs) -> u32 {
    let mut bytes = [0; 4];
    Regs(n.shared.clone()).read(4, &mut bytes, attrs).unwrap();
    u32::from_le_bytes(bytes)
}

fn assert_completion(n: &Nvm, end: u64) {
    assert_eq!(n.next_event_tick(), Some(end));
    n.advance_to(end - 1);
    let before = common::snapshot(n);
    assert_eq!(status(n, MemAttrs::DEBUG), 1);
    assert_eq!(common::snapshot(n), before);
    assert_eq!(status(n, MemAttrs::DEFAULT), 1);
    n.advance_to(end);
    assert_eq!(status(n, MemAttrs::DEFAULT), 0x41);
    assert_eq!(n.next_event_tick(), None);
}

#[test]
fn full_page_cost_is_independent_of_the_transfer_width() {
    for width in [1, 2, 4] {
        let n = clocked(26_675_000, &Props::new());
        n.advance_to(17);
        reg(&n, 0, FCTL_PROGRAM | FCTL_CHAIN);
        for offset in (0x140..0x180).step_by(width) {
            store(&n, offset, &[0x50; 4][..width]);
        }
        reg(&n, 0, 0);
        assert_eq!(&n.flash_bytes()[0x140..0x180], &[0x50; 64]);
        // ceil(530 us * 26.675 MHz), rounded once for the whole page.
        assert_completion(&n, 17 + 14_138);
    }
}

#[test]
fn programming_queues_each_store_and_survives_a_snapshot() {
    let make = || clocked(27_500_000, &Props::new());
    let n = make();
    n.advance_to(10);
    reg(&n, 0, FCTL_PROGRAM);
    store(&n, 0x140, &[1, 2, 3, 4]);
    n.advance_to(100);
    store(&n, 0x144, &[5]);
    Otp(n.shared.clone())
        .write(8, &[6], MemAttrs::DEFAULT)
        .unwrap();
    reg(&n, 0, 0);
    // A status write cannot force ready. Scan and error flags are
    // independent of it.
    reg(&n, 0x10, FSOP_START);
    assert_eq!(status(&n, MemAttrs::DEFAULT), 0x21);
    reg(&n, 4, FSTAT_READY);
    assert_eq!(status(&n, MemAttrs::DEFAULT), 1);
    let restored = make();
    common::assert_round_trip(&n, &restored);
    for device in [&n, &restored] {
        assert_eq!(device.current_tick(), 100);
        assert_eq!(&device.flash_bytes()[0x140..0x145], &[1, 2, 3, 4, 5]);
        assert_eq!(device.shared.otp.lock()[8], 6);
        assert_completion(device, 10 + 6 * 275);
    }
}

#[test]
fn only_accepted_commands_are_timed_and_resets_cancel_busy() {
    let n = clocked(1_000_000, &Props::new());
    reg(&n, 0, FCTL_ERASE);
    // Reserved page, loader write, mode-less store and sector erase.
    store(&n, 0, &[0]);
    Program(n.shared.clone())
        .write(0x240, &[0x33], MemAttrs::DEBUG)
        .unwrap();
    reg(&n, 0, 0);
    store(&n, 0x240, &[0]);
    Faux(n.shared.clone())
        .write(0, &FAUX_SECTOR.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
    reg(&n, 0, FCTL_ERASE);
    store(&n, 0x8000, &[0]);
    Faux(n.shared.clone())
        .write(0, &[0; 4], MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(n.next_event_tick(), None);
    assert_eq!(n.flash_bytes()[0x240], 0x33);
    store(&n, 0x245, &[0]);
    assert_eq!(n.flash_bytes()[0x240], 0xff);
    assert_completion(&n, 1650);
    reg(&n, 0, FCTL_ERASE | FCTL_BLOCK);
    store(&n, 0x241, &[0]);
    assert_completion(&n, 1650 + 2800);
    for warm in [true, false] {
        reg(&n, 0, FCTL_PROGRAM);
        store(&n, 0x240, &[0x55]);
        assert_eq!(status(&n, MemAttrs::DEFAULT), 1);
        if warm {
            let pin = n.sink("rst", &[WireId(1)]).unwrap();
            pin.sink.set_level(WireId(1), pin.line, Level::High);
        } else {
            n.reset(ResetKind::Cold);
        }
        assert_eq!(n.next_event_tick(), None);
        assert_eq!(status(&n, MemAttrs::DEFAULT), 0x41);
        assert_eq!(n.flash_bytes()[0x240], 0x55);
    }
}

#[test]
fn timing_settings_are_independent_and_allow_immediate_completion() {
    let props = Props::new()
        .with("page-program-us", Value::Uint(128))
        .with("byte-program-us", Value::Uint(0))
        .with("page-erase-us", Value::Uint(123))
        .with("block-erase-us", Value::Uint(456));
    let n = clocked(1_000_000, &props);
    reg(&n, 0, FCTL_PROGRAM);
    store(&n, 0x140, &[1]);
    assert_eq!(n.next_event_tick(), None);
    reg(&n, 0, FCTL_PROGRAM | FCTL_CHAIN);
    store(&n, 0x140, &[2, 3, 4, 5]);
    assert_completion(&n, 8);
    reg(&n, 0, FCTL_ERASE);
    store(&n, 0x140, &[0]);
    assert_completion(&n, 8 + 123);
    reg(&n, 0, FCTL_ERASE | FCTL_BLOCK);
    store(&n, 0x140, &[0]);
    assert_completion(&n, 8 + 123 + 456);
    assert!(Nvm::new(&Props::new().with("byte-program-us", Value::Uint(u64::MAX))).is_err());
}

#[test]
fn v1_migrates_to_idle_and_invalid_deadlines_do_not_restore() {
    let n = nvm();
    reg(&n, 0, FCTL_PROGRAM);
    store(&n, 0x240, &[0x33]);
    let original = common::snapshot(&n);
    let reader = StateReader::new(&original).unwrap();
    let (_, _, data) = reader.load_raw("dev").unwrap();
    let legacy = &data[..data.len() - 16];
    let mut catalog = Catalog::new();
    crate::register(&mut catalog).unwrap();
    let load = |n: &Nvm, version: u32, bytes: &[u8]| -> Result<()> {
        let mut shape = MachineShape::new();
        shape.add_device("dev", CLASS_NAME)?;
        let mut w = StateWriter::new(shape);
        w.raw_chunk("dev", CLASS_NAME, version, bytes)?;
        let image = w.to_vec()?;
        let reader = StateReader::new(&image)?;
        let chunk = reader.load("dev", CLASS_NAME, STATE_VERSION, catalog.migrations())?;
        n.load(&mut chunk.reader())
    };
    let restored = clocked(1_000_000, &Props::new());
    load(&restored, 1, legacy).unwrap();
    assert_eq!(common::snapshot(&restored), original);
    assert_eq!(status(&restored, MemAttrs::DEFAULT), 0x41);
    let mut bad = legacy.to_vec();
    bad.extend_from_slice(&100u64.to_le_bytes());
    bad.extend_from_slice(&100u64.to_le_bytes());
    assert!(load(&restored, 2, &bad).is_err());
    assert_eq!(common::snapshot(&restored), original);
    let last = bad.len() - 8;
    bad[last..].copy_from_slice(&110u64.to_le_bytes());
    assert!(load(&n, 2, &bad).is_err(), "an unclocked NVM cannot finish");
}
