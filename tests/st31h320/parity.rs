//! ST31H320 user SRAM parity at the bus and on the core.
use super::*;

const RAM: u32 = 0x2000_0800;
const ICR: u32 = 0x4000_218c;
const CTRL: u32 = 0x4000_2190;
const PARITY: u32 = 1 << 11;

fn read(m: &Machine, addr: u32, width: Width) -> u32 {
    m.space("se.mem")
        .unwrap()
        .read(u64::from(addr), width, MemAttrs::DEFAULT)
        .unwrap() as u32
}

#[test]
fn an_unwritten_byte_triggers_parity_only_for_guest_reads() {
    let m = services(&[]);
    assert_eq!(word(&m, RAM), 0);
    assert_eq!(read(&m, 0x2000_0070, Width::U32), 0xb5);
    assert_eq!(word(&m, ICR), 0);
    m.space("se.mem")
        .unwrap()
        .write(u64::from(RAM), Width::U8, 42, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(read(&m, RAM, Width::U8), 42);
    assert_eq!(word(&m, ICR), 0);
    read(&m, RAM, Width::U16);
    assert_eq!(word(&m, ICR), PARITY);
    assert_eq!(word(&m, RAM), 0);
}

#[test]
fn warm_reset_drops_the_bytes_and_their_parity_but_restore_keeps_both() {
    let mut m = services(&[]);
    set_word(&m, RAM, 0x1234_abcd);
    let before = m.save().unwrap();
    set_word(&m, CTRL, word(&m, CTRL) | 1 << 8);
    assert_eq!(word(&m, RAM), 0);
    let reset = m.save().unwrap();
    m.load(&before).unwrap();
    assert_eq!(read(&m, RAM, Width::U32), 0x1234_abcd);
    assert_eq!(word(&m, ICR), 0);
    m.load(&reset).unwrap();
    read(&m, RAM, Width::U32);
    assert_ne!(word(&m, ICR) & PARITY, 0);
}

#[test]
fn the_core_raises_the_parity_alarm_even_on_an_ordinary_ldr() {
    // LDR r0,=RAM; LDR r1,[r0]; B .; NOP
    let code: Vec<u8> = [0x6801_4801u32, 0xbf00_e7fe, RAM]
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect();
    let (mut m, _) = board_with(&code);
    m.run_quantum().unwrap();
    assert_ne!(word(&m, ICR) & PARITY, 0);
}

#[test]
fn the_nmi_reaction_keeps_initialized_bytes_and_validity() {
    let m = services(&[]);
    set_word(&m, CTRL, word(&m, CTRL) | 1);
    set_word(&m, RAM + 4, 0xabcd_1234);
    read(&m, RAM, Width::U8);
    assert_eq!(word(&m, ICR), PARITY);
    assert_eq!(read(&m, RAM + 4, Width::U32), 0xabcd_1234);
}

#[test]
fn prior_snapshots_keep_live_ram_until_the_next_chip_reset() {
    use rsemu_core::state::{StateReader, StateWriter};
    // Before SEC covered SRAM, the ordinary ram region was mapped directly.
    // The machine compares that shape before running any device migrations.
    let chip = include_str!("../../machines/st31h320-chip.machine")
        .replace("    alarm-source  = sec", "")
        .replace(", sram = sram", "")
        .replace("= sec.sram", "= sram");
    let source = format!("{chip}\nmachine \"legacy\" {{ instance se = st31h320() }}");
    let catalog = common::catalog();
    let mut flash = vec![0xff; 0x100];
    flash.extend(service_probe(&[]));
    let options = catalog.build_options().with_media("st31-flash", flash);
    let mut m = rsemu_core::machine::build("legacy.machine", &source, catalog.registry(), &options)
        .unwrap();
    m.run_quantum().unwrap();
    set_word(&m, RAM, 42);
    let save = m.save().unwrap();
    let input = StateReader::new(&save).unwrap();
    let mut prior = StateWriter::new(input.shape().clone());
    for chunk in input.chunks() {
        let (class, version, bytes) = input.load_raw(chunk.path).unwrap();
        let (version, bytes) = if class == "st31.sec" {
            // v1 ended immediately before the length-prefixed validity map.
            assert_eq!(version, 2);
            assert!(bytes.ends_with(&0u64.to_le_bytes()));
            (1, &bytes[..bytes.len() - 8])
        } else {
            (version, bytes)
        };
        prior.raw_chunk(chunk.path, class, version, bytes).unwrap();
    }
    let mut m = services(&[]);
    m.load(&prior.to_vec().unwrap()).unwrap();
    assert_eq!(read(&m, RAM, Width::U32), 42);
    assert_eq!(read(&m, RAM + 4, Width::U32), 0);
    assert_eq!(word(&m, ICR), 0);
    set_word(&m, CTRL, word(&m, CTRL) | 1 << 8);
    read(&m, RAM, Width::U32);
    assert_ne!(word(&m, ICR) & PARITY, 0);
}

#[test]
fn bulk_access_keeps_byte_granularity_for_parity() {
    let m = services(&[]);
    let space = m.space("se.mem").unwrap();
    let data = [0x5a; 17];
    let mut bytes = [0; 17];
    let at = u64::from(RAM + 1);
    space.write_bytes(at, &data, MemAttrs::DEBUG).unwrap();
    space.read_bytes(at, &mut bytes, MemAttrs::DEFAULT).unwrap();
    assert_eq!(bytes, data);
    space
        .read_bytes(at - 1, &mut bytes, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(bytes[0], 0);
    assert_eq!(word(&m, ICR), 0);
    read(&m, RAM, Width::U8);
    assert_eq!(word(&m, ICR), PARITY);
}

#[test]
fn a_parity_alarm_during_a_flash_copy_aborts_before_the_first_write() {
    const DEST: u32 = 0x0010_0800;
    for call in [(6, [RAM, 4, DEST]), (7, [RAM, DEST, 0])] {
        let (mut m, _) = board_with(&service_probe(&[call]));
        m.step_until(GlobalTime::from_nanos(10_000)).unwrap();
        assert_ne!(word(&m, ICR) & PARITY, 0, "slot {}", call.0);
        assert_eq!(word(&m, DEST), u32::MAX, "slot {}", call.0);
    }
}
