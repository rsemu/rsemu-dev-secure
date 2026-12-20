use super::*;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn spi(protected: u16) -> (Ataes132a, Arc<SpiBus>) {
    let bus = Arc::new(SpiBus::new());
    let dev = Ataes132a::build(
        Bus::Spi(bus.clone(), ChipSelect(1)),
        0,
        protected,
        DEFAULT_SERIAL,
    );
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
    from.save(&mut w.chunk("chip", CLASS_NAME, CLASS.version)?)?;
    let bytes = w.to_vec()?;
    let reader = StateReader::new(&bytes)?;
    let chunk = reader.load("chip", CLASS_NAME, CLASS.version, &Migrations::new())?;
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
    for (hi, code) in [(1, DENIED), (0xf2, BAD_ADDRESS)] {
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
    let dev = Ataes132a::build(Bus::I2c(bus.clone()), 0x50, 0, DEFAULT_SERIAL);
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

const DEVICE_INFO: [u8; 9] = [9, 0x0c, 0, 0, 6, 0, 0, 0xa9, 0xe7];
const DEVICE_REPLY: [u8; 6] = [6, 0, 0x0a, 0, 0x44, 0];

fn request(op: u8, p1: u16, p2: u16) -> [u8; 9] {
    let [a, b] = p1.to_be_bytes();
    let [c, d] = p2.to_be_bytes();
    let mut data = [9, op, 0, a, b, c, d, 0, 0];
    let crc = checksum(&data[..7]);
    data[7..].copy_from_slice(&crc);
    data
}

fn spi_write(bus: &SpiBus, data: &[u8]) {
    let mut tx = vec![WRITE, 0xfe, 0];
    tx.extend_from_slice(data);
    frame(bus, &tx);
}

fn spi_read(bus: &SpiBus, n: usize) -> Vec<u8> {
    let mut tx = vec![READ, 0xfe, 0];
    tx.resize(3 + n, 0);
    frame(bus, &tx)[3..].to_vec()
}

#[test]
fn spi_info_status_and_pointer_rewind() {
    // Atmel-8914C Appendix M.2.
    assert_eq!(checksum(&[9, 2, 2, 0, 0, 0, 0]), [0xf9, 0x60]);
    assert_eq!(request(INFO, 6, 0), DEVICE_INFO);
    let (d, b) = spi(0);
    for (selector, result) in [
        (12, [0xff, 0xff, 0xf8, 0x0d]),
        (0, [0, 0, 0x78, 0]),
        (5, [0xff, 0xff, 0xf8, 0x0d]),
        (6, [10, 0, 0x44, 0]),
        (12, [0xff, 0xff, 0xf8, 0x0d]),
    ] {
        spi_write(&b, &request(INFO, selector, 0));
        assert_eq!(frame(&b, &[RDSR, 0])[1], RRDY);
        assert_eq!(spi_read(&b, 2), [6, 0]);
        assert_eq!(spi_read(&b, 4), result);
        assert_eq!(spi_read(&b, 1), [0xff]);
        assert_eq!(frame(&b, &[RDSR, 0])[1], RRDY);
    }
    frame(&b, &[WRITE, 0xff, 0xe0, 0]);
    assert_eq!(spi_read(&b, 6), [6, 0, 0xff, 0xff, 0xf8, 0x0d]);
    frame(&b, &[WREN]);
    frame(&b, &[WRITE, 0, 0, 0x5a]);
    spi_write(&b, &request(INFO, 12, 0));
    assert_eq!(spi_read(&b, 6), [6, 0, 0, 0, 0x78, 0]);
    d.reset(ResetKind::Cold);
    spi_write(&b, &request(INFO, 12, 0));
    assert_eq!(spi_read(&b, 6), [6, 0, 0xff, 0xff, 0xf8, 0x0d]);
}

#[test]
fn spi_frame_integrity_errors_do_not_publish_a_response() {
    let (_, b) = spi(0);
    spi_write(&b, &DEVICE_INFO);
    assert_eq!(spi_read(&b, 6), DEVICE_REPLY);
    let mut corrupt = DEVICE_INFO;
    corrupt[7] ^= 1;
    for invalid in [&corrupt[..], &DEVICE_INFO[..3], &[3, 0, 0]] {
        spi_write(&b, invalid);
        assert_eq!(frame(&b, &[RDSR, 0])[1], CRCE);
        assert_eq!(spi_read(&b, 4), [0xff; 4]);
        frame(&b, &[WRITE, 0xff, 0xe0, 0]);
        assert_eq!(frame(&b, &[RDSR, 0])[1], 0);
    }
    spi_write(&b, &[0x41; 65]);
    assert_eq!(frame(&b, &[RDSR, 0])[1], CRCE | EERR);
    frame(&b, &[WRITE, 0xff, 0xe0, 0]);
    assert_eq!(frame(&b, &[RDSR, 0])[1], EERR);
    let mut padded = DEVICE_INFO.to_vec();
    padded.resize(80, 0xff);
    spi_write(&b, &padded);
    assert_eq!(spi_read(&b, 6), DEVICE_REPLY);
    padded[12] = 1;
    spi_write(&b, &padded);
    assert_eq!(frame(&b, &[RDSR, 0])[1], CRCE | EERR);
}

#[test]
fn valid_but_unsupported_commands_and_protected_locations_are_refused() {
    let (_, b) = spi(1);
    let mut mode = DEVICE_INFO;
    mode[2] = 1;
    let crc = checksum(&mode[..7]);
    mode[7..].copy_from_slice(&crc);
    for packet in [
        mode,
        request(INFO, 1, 0),
        request(INFO, 6, 1),
        request(BLOCK_READ, 0xf000, 0),
        request(0xff, 0, 0),
        request(3, 0, 0),
    ] {
        spi_write(&b, &packet);
        assert_eq!(frame(&b, &[RDSR, 0])[1], RRDY | EERR);
        assert_eq!(spi_read(&b, 4), [4, PARSE, 0x99, 0xe3]);
    }
    for addr in [0, 0xf007, 0xf008, 0xf100, 0xf200] {
        spi_write(&b, &request(BLOCK_READ, addr, 2));
        assert_eq!(spi_read(&b, 4), [4, BAD_ADDRESS, 0x18, 0x30]);
    }
    for hi in [0xf0, 0xf2] {
        frame(&b, &[WREN]);
        frame(&b, &[WRITE, hi, 0, 0x00]);
        assert_eq!(spi_read(&b, 4), [4, BAD_ADDRESS, 0x18, 0x30]);
        assert_eq!(frame(&b, &[READ, hi, 0, 0])[3], 0xff);
        assert_eq!(frame(&b, &[RDSR, 0])[1], EERR);
    }
    spi_write(&b, &request(INFO, 5, 0));
    assert_eq!(spi_read(&b, 6), [6, 0, 0xff, 0xff, 0xf8, 0x0d]);
}

fn i2c_device(serial: u64) -> (Ataes132a, Arc<I2cBus>) {
    let props = Props::new()
        .with_hosts(Arc::default())
        .with("bus", "id")
        .with("interface", "i2c")
        .with("serial", serial);
    let d = Ataes132a::new(&props).unwrap();
    d.attach().unwrap();
    let b = i2c::buses::open(props.hosts().unwrap(), "id").unwrap();
    (d, b)
}

fn address(b: &I2cBus, at: u16) {
    assert_eq!(b.start(Address::Seven(0x50), Direction::Write), Ack::Ack);
    for byte in at.to_be_bytes() {
        assert_eq!(b.write(byte), Ack::Ack);
    }
}
fn i2c_read(b: &I2cBus, at: u16, n: usize) -> Vec<u8> {
    address(b, at);
    assert_eq!(b.start(Address::Seven(0x50), Direction::Read), Ack::Ack);
    let out = (0..n)
        .map(|i| {
            let v = b.peek();
            assert_eq!(b.read(if i + 1 == n { Ack::Nack } else { Ack::Ack }), v);
            v
        })
        .collect();
    b.stop();
    out
}
fn i2c_write(b: &I2cBus, data: &[u8]) {
    address(b, RESPONSE);
    for &byte in data {
        assert_eq!(b.write(byte), Ack::Ack);
    }
    b.stop();
}

#[test]
fn i2c_public_serial_needs_block_read_and_is_read_only() {
    let (_, b) = i2c_device(0x0102_0304_0506_0708);
    assert_eq!(i2c_read(&b, 0xf000, 8), [0xff; 8]);
    assert_eq!(i2c_read(&b, STATUS, 1), [EERR]);
    address(&b, 0xf000);
    assert_eq!(b.write(0), Ack::Nack);
    b.stop();
    assert_eq!(i2c_read(&b, RESPONSE, 4), [4, BAD_ADDRESS, 0x18, 0x30]);
    i2c_write(&b, &request(BLOCK_READ, 0xf000, 8));
    assert_eq!(i2c_read(&b, STATUS, 1), [RRDY]);
    assert_eq!(
        i2c_read(&b, RESPONSE, 12),
        [12, 0, 1, 2, 3, 4, 5, 6, 7, 8, 0xcd, 0x71]
    );
    i2c_write(&b, &request(BLOCK_READ, 0xf01a, 1));
    assert_eq!(i2c_read(&b, RESPONSE, 5), [5, 0, 10, 0, 0x78]);
    i2c_write(&b, &request(INFO, 12, 0));
    assert_eq!(i2c_read(&b, RESPONSE, 6), [6, 0, 0, 0, 0x78, 0]);
}

#[test]
fn i2c_snapshots_resume_fragmented_commands_and_responses() {
    let (d, b) = i2c_device(7);
    let (copy, next) = i2c_device(7);
    i2c_write(&b, &DEVICE_INFO[..5]);
    assert_eq!(i2c_read(&b, STATUS, 1), [CRCE]);
    restore(&d, &copy).unwrap();
    i2c_write(&next, &DEVICE_INFO[5..]);
    assert_eq!(i2c_read(&next, STATUS, 1), [RRDY]);
    assert_eq!(i2c_read(&next, RESPONSE, 3), DEVICE_REPLY[..3]);
    restore(&copy, &d).unwrap();
    assert_eq!(i2c_read(&b, RESPONSE, 3), DEVICE_REPLY[3..]);
    assert!(restore(&copy, &i2c_device(8).0).is_err());
}

#[test]
fn spi_snapshot_restores_a_fragment_across_chip_selects() {
    let (d, b) = spi(0);
    let (copy, next) = spi(0);
    spi_write(&b, &DEVICE_INFO[..3]);
    assert_eq!(frame(&b, &[RDSR, 0])[1], CRCE);
    restore(&d, &copy).unwrap();
    spi_write(&next, &DEVICE_INFO[3..]);
    assert_eq!(spi_read(&next, 6), DEVICE_REPLY);
    spi_write(&next, &request(BLOCK_READ, 0xf004, 4));
    assert_eq!(spi_read(&next, 6), [8, 0, 0, 0, 0, 1]);
}

// Construct the published v1 layout independently of the current save code.
fn load_legacy(to: &Ataes132a, used: u8) -> Result<()> {
    let mut shape = MachineShape::new();
    shape.add_device("chip", CLASS_NAME)?;
    let mut w = StateWriter::new(shape);
    {
        let mut c = w.chunk("chip", CLASS_NAME, 1)?;
        c.write_bytes(&[0xff; CAPACITY])?;
        c.write_u16(if used > 0 { 0x40 } else { RESPONSE })?;
        c.write_u8(if used > 0 { WEN } else { RRDY })?;
        c.write_bytes(&[4, 0, 0x98, 3])?;
        c.write_u8(2)?;
        c.write_bool(used > 0)?;
        c.write_bool(used > 0)?;
        c.write_u8(if used > 0 { WRITE } else { 0 })?;
        c.write_u8(if used > 0 { 2 } else { 0 })?;
        c.write_u8(0)?;
        c.write_bytes(&[0x42; PAGE])?;
        c.write_u8(used)?;
    }
    let mut catalog = rsemu_core::machine::Catalog::new();
    crate::register(&mut catalog)?;
    let bytes = w.to_vec()?;
    let reader = StateReader::new(&bytes)?;
    let chunk = reader.load("chip", CLASS_NAME, CLASS.version, catalog.migrations())?;
    to.load(&mut chunk.reader())
}

#[test]
fn version_one_migration_preserves_reply_offset_staged_data_and_overflow() {
    let (d, b) = spi(0);
    load_legacy(&d, 0).unwrap();
    assert_eq!(spi_read(&b, 2), [0x98, 3]);
    spi_write(&b, &DEVICE_INFO);
    assert_eq!(spi_read(&b, 6), DEVICE_REPLY);
    for used in [33, 1] {
        b.select(Some(ChipSelect(1)));
        load_legacy(&d, used).unwrap();
        b.select(None);
        let expected = if used == 1 { 0x42 } else { 0xff };
        assert_eq!(frame(&b, &[READ, 0, 0x40, 0, 0])[3..], [expected, 0xff]);
    }
    assert!(load_legacy(&d, 34).is_err());
}
