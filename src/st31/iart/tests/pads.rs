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
fn older_snapshots_get_idle_pad_and_sampling_state() {
    for (version, missing) in [(1, 5), (2, 3)] {
        let (iart, _) = setup();
        let original = common::snapshot(&iart);
        let reader = StateReader::new(&original).unwrap();
        let (_, _, bytes) = reader.load_raw("dev").unwrap();
        let mut shape = MachineShape::new();
        shape.add_device("dev", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        wr.raw_chunk("dev", CLASS_NAME, version, &bytes[..bytes.len() - missing])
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
}

fn contacts() -> (Iart, WireSource, WireSource) {
    let card = Iart::build(None).unwrap();
    let reader = input(&card, "io0-in", WireId(1));
    reader.set(Level::High);
    let id = WireId(2);
    let wire = Wire::builder().source(id).resolved(Pull::Up).build_shared();
    let out = WireSource::new(wire, id);
    card.connect("io0-out", out.clone()).unwrap();
    card.announce("io0-out");
    (card, reader, out)
}

// One physical character through the end of parity. The caller supplies
// the two stop bits and can inspect the card's response during them.
fn send(card: &Iart, reader: &WireSource, start: u64, levels: u8, parity: bool) {
    card.advance_to(start);
    reader.set(Level::Low);
    for bit in 0..8 {
        card.advance_to(start + 8 * (bit + 1));
        reader.set(Level::from_bool(levels & (1 << bit) != 0));
    }
    card.advance_to(start + 72);
    reader.set(Level::from_bool(parity));
    card.advance_to(start + 80);
    reader.set(Level::High);
}

#[test]
fn t0_parity_error_requests_a_repeat_and_preserves_the_buffer_index() {
    let (card, reader, out) = contacts();
    let control = ctrl::RUN | ctrl::RAM_BUFFER;
    poke(&card, 0x24, 1);
    poke(&card, 8, control);
    send(&card, &reader, 0, 0x53, true); // four ones, incorrect parity
    assert_eq!(peek(&card, 0x10) & stat::SW, stat::PAR_ERR);
    card.advance_to(83);
    assert_eq!(out.drive_state(), Drive::HiZ);
    card.advance_to(84);
    assert_eq!(out.drive_state(), Drive::Low);
    poke(&card, 8, control | ctrl::CONV | ctrl::NO_PARITY);
    let (back, r, restored) = contacts();
    common::assert_round_trip(&card, &back);
    for (c, input, response) in [(&card, &reader, &out), (&back, &r, &restored)] {
        c.advance_to(95);
        assert_eq!(response.drive_state(), Drive::Low);
        c.advance_to(96);
        assert_eq!(response.drive_state(), Drive::HiZ);
        assert_eq!(peek(c, 0x28), 0);
        poke(c, 0x10, !stat::PAR_ERR);
        // The repeated character still uses the previous framing.
        send(c, input, 120, 0x53, false);
        c.advance_to(215);
        assert_eq!(peek(c, 0x28), 0);
        c.advance_to(216);
        assert_eq!(peek(c, 0x28), 1);
        assert_eq!(peek(c, 0x10) & (stat::SW | stat::RX_FULL), stat::RX_FULL);
        let mut b = [0u8];
        c.regs.ram.read_at(0, &mut b).unwrap();
        assert_eq!(b[0], 0x53);
    }
    assert_eq!(common::snapshot(&card), common::snapshot(&back));
}

#[test]
fn t0_reader_nack_repeats_the_original_character_before_the_holding_register() {
    let (card, reader, out) = contacts();
    let control = ctrl::RUN | ctrl::PUSH_PULL_EN;
    poke(&card, 8, control);
    poke(&card, 0x18, 0x01);
    poke(&card, 0x18, 0x00);
    assert_eq!(out.drive_state(), Drive::Low);
    card.advance_to(8);
    assert_eq!(out.drive_state(), Drive::High);
    poke(&card, 8, control | ctrl::CONV | ctrl::NO_REPLY);
    card.advance_to(72);
    assert_eq!(out.drive_state(), Drive::High); // parity
    card.advance_to(80);
    assert_eq!(out.drive_state(), Drive::HiZ);
    reader.set(Level::Low);
    card.advance_to(84);
    assert_ne!(peek(&card, 0x10) & stat::TX_ERR, 0);
    reader.set(Level::High);
    card.advance_to(96);
    let (back, _, restored) = contacts();
    common::assert_round_trip(&card, &back);
    for (c, pin) in [(&card, &out), (&back, &restored)] {
        c.advance_to(119);
        assert_eq!(pin.drive_state(), Drive::HiZ);
        assert_eq!(peek(c, 0x10) & (stat::TX_RDY | stat::NO_TX), 0);
        c.advance_to(120);
        assert_eq!(pin.drive_state(), Drive::Low);
        c.advance_to(128);
        assert_eq!(pin.drive_state(), Drive::High);
        c.advance_to(136);
        assert_eq!(pin.drive_state(), Drive::Low);
        c.advance_to(216);
        assert_ne!(peek(c, 0x10) & stat::TX_RDY, 0);
        c.advance_to(232);
        assert_eq!(pin.drive_state(), Drive::High); // inverse 00
        c.advance_to(312);
        assert_ne!(peek(c, 0x10) & stat::NO_TX, 0);
    }
}

#[test]
fn inverse_parity_and_framing_errors_store_data_when_reply_is_disabled() {
    let (card, reader, out) = contacts();
    poke(&card, 8, ctrl::RUN | ctrl::CONV | ctrl::NO_REPLY);
    send(&card, &reader, 0, 0x03, true);
    card.advance_to(96);
    assert_eq!(peek(&card, 0x10) & stat::SW, 0);
    assert_eq!(peek(&card, 0x1c), 0x3f);
    send(&card, &reader, 100, 0x03, false);
    reader.set(Level::Low);
    card.advance_to(192);
    assert_eq!(out.drive_state(), Drive::HiZ);
    reader.set(Level::High);
    card.advance_to(196);
    assert_eq!(peek(&card, 0x10) & stat::SW, stat::PAR_ERR | stat::FRM_ERR);
    assert_eq!(peek(&card, 0x1c), 0x3f);
}

#[test]
fn short_frames_ignore_false_starts_and_resume_in_the_data_bits() {
    let (card, reader, _) = contacts();
    poke(
        &card,
        8,
        ctrl::RUN | ctrl::STOP_BIT | ctrl::NO_PARITY | ctrl::HALF_ETU,
    );
    poke(&card, 0x0c, stat::RX_FULL);
    reader.set(Level::Low);
    card.advance_to(1);
    reader.set(Level::High);
    card.advance_to(2);
    assert_eq!(card.next_event_tick(), None);
    card.advance_to(8);
    reader.set(Level::Low);
    card.advance_to(12);
    reader.set(Level::High);
    card.advance_to(28);
    let (back, line, _) = contacts();
    common::assert_round_trip(&card, &back);
    for (c, pin) in [(&card, &reader), (&back, &line)] {
        pin.set(Level::Low);
        c.advance_to(44);
        pin.set(Level::High);
        c.advance_to(47);
        assert_eq!(peek(c, 0x10) & stat::RX_FULL, 0);
        c.advance_to(48);
        assert!(c.regs.state.lock().irq_latch);
    }
    let (copy, _, _) = contacts();
    common::assert_round_trip(&card, &copy);
    assert!(copy.regs.state.lock().irq_latch);
    assert_eq!(peek(&copy, 0x10) & stat::RX_FULL, stat::RX_FULL);
    assert!(!copy.regs.state.lock().irq_latch);
    assert_eq!(peek(&copy, 0x1c), 0x0f);
}
