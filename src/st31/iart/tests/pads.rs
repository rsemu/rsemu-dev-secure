//! Software-driven IO0, input sampling and wake-up edges.

use super::*;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};
use rsemu_core::sync::AtomicU32;
use rsemu_core::wire::{Pull, Wire, WireSink};

fn input(iart: &Iart, name: &str, id: WireId) -> WireSource {
    let pin = iart.sink(name, &[id]).unwrap();
    let wire = Wire::builder()
        .source(id)
        .sink_weak(Arc::downgrade(&pin.sink), pin.line)
        .build_shared();
    WireSource::new(wire, id)
}

#[test]
fn io0_is_open_drain_and_requires_the_output_enable() {
    let (iart, _) = setup();
    assert_eq!(peek(&iart, 0), 0xffff);
    let enable = input(&iart, "io-en", WireId(1));
    let reader = input(&iart, "io0-in", WireId(2));
    reader.set(Level::High);
    let id = WireId(3);
    let wire = Wire::builder().source(id).resolved(Pull::Up).build_shared();
    let output = WireSource::new(wire, id);
    iart.connect("io0-out", output.clone()).unwrap();
    iart.announce("io0-out");
    poke(&iart, 0, 0);
    enable.set(Level::High);
    assert_eq!(output.drive_state(), Drive::HiZ);
    assert_eq!(peek(&iart, 0), 0xffff);
    poke(&iart, 0, 0);
    assert_eq!(output.drive_state(), Drive::Low);
    assert_eq!(peek(&iart, 0), 0xfffe);
    enable.set(Level::Low);
    assert_eq!(output.drive_state(), Drive::HiZ);
    enable.set(Level::High);
    assert_eq!(output.drive_state(), Drive::Low);
    poke(&iart, 0, 1);
    assert_eq!(output.drive_state(), Drive::HiZ);
    reader.set(Level::Low);
    assert_eq!(peek(&iart, 0), 0xfffe);
    reader.set(Level::High);
    poke(&iart, 8, ctrl::RUN);
    poke(&iart, 0, 0);
    poke(&iart, 8, 0);
    assert_eq!(peek(&iart, 0), 0xffff);
}

#[derive(Debug, Default)]
struct Edges(AtomicU32);

impl WireSink for Edges {
    fn set_level(&self, _: WireId, _: u32, level: Level) {
        if level.is_high() {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[test]
fn wake_requires_a_falling_io_edge_while_clk_high_in_software_mode() {
    let (iart, _) = setup();
    let io = input(&iart, "io0-in", WireId(1));
    let clk = input(&iart, "clk-pad", WireId(2));
    let id = WireId(3);
    let pulses = Arc::new(Edges::default());
    let wire = Wire::builder()
        .source(id)
        .sink(pulses.clone(), 0)
        .build_shared();
    iart.connect("wake", WireSource::new(wire, id)).unwrap();
    let fall = || {
        io.set(Level::High);
        io.set(Level::Low);
    };
    assert_eq!(peek(&iart, 0), 0xfffa);
    clk.set(Level::High);
    fall();
    poke(&iart, 0x34, u32::MAX);
    assert_eq!(peek(&iart, 0x34), 5);
    clk.set(Level::Low);
    fall();
    clk.set(Level::High);
    poke(&iart, 8, ctrl::RUN);
    fall();
    poke(&iart, 8, 0);
    poke(&iart, 0, 0);
    fall();
    poke(&iart, 0, 1);
    assert_eq!(pulses.0.load(Ordering::Relaxed), 0);
    fall();
    io.set(Level::Low);
    assert_eq!(pulses.0.load(Ordering::Relaxed), 1);
    fall();
    assert_eq!(pulses.0.load(Ordering::Relaxed), 2);
    clk.set(Level::Low);
    let (back, _) = setup();
    common::assert_round_trip(&iart, &back);
    assert_eq!(peek(&back, 0), 0xfffa);
    iart.reset(ResetKind::Warm);
    assert_eq!(peek(&iart, 0), 0xfffa);
    assert_eq!(peek(&iart, 0x34), 1);
}

#[test]
fn a_v1_snapshot_has_idle_pads() {
    let (iart, _) = setup();
    let original = common::snapshot(&iart);
    let reader = StateReader::new(&original).unwrap();
    let (_, _, bytes) = reader.load_raw("dev").unwrap();
    let mut shape = MachineShape::new();
    shape.add_device("dev", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    wr.raw_chunk("dev", CLASS_NAME, 1, &bytes[..bytes.len() - 2])
        .unwrap();
    let previous = wr.to_vec().unwrap();
    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let reader = StateReader::new(&previous).unwrap();
    let chunk = reader
        .load("dev", CLASS_NAME, STATE_VERSION, &steps)
        .unwrap();
    let (back, _) = setup();
    back.load(&mut chunk.reader()).unwrap();
    assert_eq!(common::snapshot(&back), original);
}
