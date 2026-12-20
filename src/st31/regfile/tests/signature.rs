//! Register-level tests for the signature unit, including snapshot
//! compatibility and contexts entered from a handler.

use super::*;
use rsemu_core::machine::Catalog;
use rsemu_core::state::{MachineShape, StateReader, StateWriter};
use rsemu_cpu_arm::v7m::observe::{Event, Observer};
use rsemu_cpu_arm::v7m::sys::Exception;

fn insn(exception: Exception, first: u16) -> Event {
    Event::Instruction {
        exception,
        pc: 0x0010_0400,
        first,
        second: None,
        conditional_branch: false,
    }
}

fn write(exception: Exception, value: u32) -> Event {
    Event::Data {
        exception,
        address: 0x2000_1000,
        width: Width::U32,
        value,
        write: true,
    }
}

#[test]
fn custom_seeds_global_wrap_pause_and_park() {
    let s = RegFile::build(&CS);
    poke(&s, 0x08, 7);
    poke(&s, 0x10, 0x5678);
    poke(&s, 0x14, 0xffff_ffff);
    poke(&s, 0x18, 0x5678);
    poke(&s, 0, 1);
    s.regs.observe(insn(Exception::THREAD, 0x2333));
    s.regs.observe(write(Exception::THREAD, 0x1234_5678));
    poke(&s, 0x08, 0x17);
    s.regs.observe(insn(Exception::THREAD, 0x2344));
    s.regs.observe(write(Exception::THREAD, 7));
    poke(&s, 0x08, 7);
    let pin = s.sink("park", &[WireId(1)]).unwrap();
    pin.sink.set_level(WireId(1), pin.line, Level::High);
    assert!(!s.regs.active());
    pin.sink.set_level(WireId(1), pin.line, Level::Low);
    assert!(s.regs.active());
    s.regs.observe(write(Exception::THREAD, 0x89ab_cdef));
    assert_eq!(peek(&s, 0x10), 0x9177);
    assert_eq!(peek(&s, 0x18), 0x82b9);
    s.regs.observe(Event::Instruction {
        exception: Exception::THREAD,
        pc: 0x0010_0402,
        first: 0xd100,
        second: None,
        conditional_branch: true,
    });
    assert_eq!(peek(&s, 0x10), 0xffff);
    assert_eq!(peek(&s, 0x14), 0x9176);
    assert_eq!(peek(&s, 0x18), 0x82b9);
    s.reset(ResetKind::Warm);
    assert!(!s.regs.active());
    assert_eq!(peek(&s, 0x14), 0);
    assert_eq!(peek(&s, 0x18), 0xffff);
}

#[test]
fn the_enabling_store_binds_the_handler_even_if_preempted_immediately() {
    let s = RegFile::build(&CS);
    poke(&s, 0x08, 5);
    poke(&s, 0, 1);
    s.regs.observe(Event::Data {
        exception: Exception::IRQ0,
        address: 0x3000_0000,
        width: Width::U32,
        value: 1,
        write: true,
    });
    s.regs.observe(Event::Exception(Exception::NMI));
    let restored = RegFile::build(&CS);
    common::assert_round_trip(&s, &restored);
    for s in [&s, &restored] {
        s.regs.observe(insn(Exception::NMI, 0x2301));
        s.regs.observe(insn(Exception::IRQ0, 0x2344));
        s.regs.observe(insn(Exception::THREAD, 0x2300));
        assert_eq!(peek(s, 0x0c), 1);
        assert_eq!(peek(s, 0x10), 0xe443);
        assert_eq!(peek(s, 0x18), 0xffff);
        poke(s, 4, 1);
        assert!(!s.regs.active());
        assert_eq!(peek(s, 0x0c), 1);
        poke(s, 0, 1);
        assert_eq!(peek(s, 0x0c), 0);
    }
}

#[test]
fn an_old_snapshot_keeps_the_registers_and_starts_in_thread_mode() {
    let mut catalog = Catalog::new();
    crate::register(&mut catalog).unwrap();
    for enabled in [0, 1] {
        let mut shape = MachineShape::new();
        shape.add_device("cs", CS.class).unwrap();
        let mut writer = StateWriter::new(shape);
        {
            let mut chunk = writer.chunk("cs", CS.class, 1).unwrap();
            for word in [enabled, 0, 0, 0, 0x5678, 0x7654_3210, 0xabcd] {
                chunk.write_u32(word).unwrap();
            }
        }
        let bytes = writer.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("cs", CS.class, CS_CLASS.version, catalog.migrations())
            .unwrap();
        let s = RegFile::build(&CS);
        s.load(&mut chunk.reader()).unwrap();
        assert_eq!(s.regs.active(), enabled != 0);
        s.regs.observe(insn(Exception::IRQ0, 0x2344));
        s.regs.observe(insn(Exception::THREAD, 0x2333));
        assert_eq!(peek(&s, 0x10), if enabled == 0 { 0x5678 } else { 0x9177 });
        assert_eq!(peek(&s, 0x14), 0x7654_3210);
        assert_eq!(peek(&s, 0x18), 0xabcd);
    }
}

#[test]
fn inconsistent_snapshot_contexts_are_rejected_without_changing_the_unit() {
    let s = RegFile::build(&CS);
    poke(&s, 0x10, 0x4321);
    let before = common::snapshot(&s);
    for (enabled, owner) in [(1, u32::MAX), (0, 0), (1, 512)] {
        let mut shape = MachineShape::new();
        shape.add_device("cs", CS.class).unwrap();
        let mut writer = StateWriter::new(shape);
        {
            let mut chunk = writer.chunk("cs", CS.class, CS_CLASS.version).unwrap();
            for word in [enabled, 0, 0, 0, 0xffff, 0, 0xffff, owner] {
                chunk.write_u32(word).unwrap();
            }
        }
        let bytes = writer.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("cs", CS.class, CS_CLASS.version, &Default::default())
            .unwrap();
        assert!(s.load(&mut chunk.reader()).is_err());
        assert_eq!(before, common::snapshot(&s));
    }
}
