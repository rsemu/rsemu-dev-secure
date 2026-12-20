use super::*;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn spi(protected: u16) -> (Ataes132a, Arc<SpiBus>) {
    let bus = Arc::new(SpiBus::new());
    let dev = Ataes132a::build(Bus::Spi(bus.clone(), ChipSelect(1)), 0, protected);
    dev.attach().unwrap();
    (dev, bus)
}

fn frame(bus: &SpiBus, data: &[u8]) -> Vec<u8> {
    bus.select(Some(ChipSelect(1)));
    let rx = data
        .iter()
        .map(|&b| bus.transfer(u32::from(b)) as u8)
        .collect();
    bus.select(None);
    rx
}

fn restore(from: &Ataes132a, to: &Ataes132a) -> Result<()> {
    let mut shape = MachineShape::new();
    shape.add_device("chip", CLASS_NAME)?;
    let mut w = StateWriter::new(shape);
    from.save(&mut w.chunk("chip", CLASS_NAME, 1)?)?;
    let bytes = w.to_vec()?;
    let reader = StateReader::new(&bytes)?;
    let chunk = reader.load("chip", CLASS_NAME, 1, &Migrations::new())?;
    to.load(&mut chunk.reader())
}

#[test]
fn spi_writes_consume_enable_and_report_the_result_in_fragments() {
    let (dev, bus) = spi(0);
    frame(&bus, &[WRITE, 0, 0, 0xa5]);
    assert_eq!(frame(&bus, &[RDSR, 0])[1], RRDY | EERR);
    assert_eq!(frame(&bus, &[READ, 0, 0, 0])[3], 0xff);
    frame(&bus, &[WREN]);
    assert_ne!(frame(&bus, &[RDSR, 0])[1] & WEN, 0);
    frame(&bus, &[WRDI]);
    assert_eq!(frame(&bus, &[RDSR, 0])[1] & WEN, 0);
    frame(&bus, &[WREN]);
    frame(&bus, &[WRITE, 0, 0, 0x42]);
    assert_eq!(frame(&bus, &[RDSR, 0])[1], RRDY);
    assert_eq!(&frame(&bus, &[READ, 0xfe, 0, 0, 0])[3..], &[4, 0]);
    assert_eq!(
        &frame(&bus, &[READ, 0xfe, 0, 0, 0, 0])[3..],
        &[0x98, 3, 0xff]
    );
    frame(&bus, &[WRITE, 0xff, 0xe0, 0]);
    assert_eq!(&frame(&bus, &[READ, 0xfe, 0, 0, 0])[3..], &[4, 0]);
    dev.reset(ResetKind::Warm);
    assert_eq!(frame(&bus, &[READ, 0, 0, 0])[3], 0x42);
    assert_eq!(frame(&bus, &[RDSR, 0])[1], 0);
}

#[test]
fn invalid_pages_are_atomic_and_protected_zones_stay_closed() {
    let (_, bus) = spi(1 << 1);
    for addr in [0x001fu16, 0x00ff, 0x0fff] {
        let [hi, lo] = addr.to_be_bytes();
        frame(&bus, &[WREN]);
        frame(&bus, &[WRITE, hi, lo, 7, 8]);
        assert_eq!(
            &frame(&bus, &[READ, 0xfe, 0, 0, 0, 0, 0])[3..],
            &[4, 2, 0x18, 12]
        );
        assert_eq!(&frame(&bus, &[READ, hi, lo, 0, 0])[3..], &[0xff, 0xff]);
    }
    for (hi, code) in [(1, DENIED), (0xf2, BAD_ADDRESS), (0xfe, PARSE)] {
        frame(&bus, &[WREN]);
        frame(&bus, &[WRITE, hi, 0, 0x12]);
        assert_eq!(frame(&bus, &[RDSR, 0])[1], RRDY | EERR);
        assert_eq!(frame(&bus, &[READ, 0xfe, 0, 0, 0])[4], code);
    }
    assert_eq!(frame(&bus, &[READ, 1, 0, 0])[3], 0xff);
    assert_eq!(frame(&bus, &[RDSR, 0])[1], EERR);
}

#[test]
fn snapshot_restores_staged_page_before_cs_release() {
    let (d, b) = spi(0);
    let (copy, restored) = spi(0);
    frame(&b, &[WREN]);
    b.select(Some(ChipSelect(1)));
    for byte in [2, 0, 0x40, 0x12] {
        b.transfer(byte);
    }
    assert_eq!(d.target.part.lock().user[0x40], 0xff);
    restored.select(Some(ChipSelect(1)));
    restore(&d, &copy).unwrap();
    for bus in [b, restored] {
        bus.transfer(0x34);
        bus.select(None);
        assert_eq!(&frame(&bus, &[READ, 0, 0x40, 0, 0])[3..], &[0x12, 0x34]);
    }
}

#[test]
fn i2c_random_read_repeated_start_and_overlong_write() {
    let bus = Arc::new(I2cBus::new());
    let dev = Ataes132a::build(Bus::I2c(bus.clone()), 0x50, 0);
    dev.attach().unwrap();
    let address = Address::Seven(0x50);
    let begin = |hi, lo| {
        assert_eq!(bus.start(address, Direction::Write), Ack::Ack);
        assert_eq!(bus.write(hi), Ack::Ack);
        bus.write(lo)
    };
    assert_eq!(begin(0x12, 0x34), Ack::Nack);
    bus.stop();
    assert_eq!(begin(0x0e, 0x20), Ack::Ack);
    for b in 0..32 {
        assert_eq!(bus.write(b), Ack::Ack);
    }
    bus.stop();
    begin(0x0e, 0x20);
    for _ in 0..33 {
        bus.write(0);
    }
    bus.stop();
    begin(0xff, 0xf0);
    assert_eq!(bus.start(address, Direction::Read), Ack::Ack);
    assert_eq!(bus.read(Ack::Nack), EERR | RRDY);
    bus.stop();
    begin(0x0e, 0x20);
    assert_eq!(bus.start(address, Direction::Read), Ack::Ack);
    for i in 0..32 {
        assert_eq!(bus.peek(), i);
        assert_eq!(bus.read(if i == 31 { Ack::Nack } else { Ack::Ack }), i);
    }
    bus.stop();
}
