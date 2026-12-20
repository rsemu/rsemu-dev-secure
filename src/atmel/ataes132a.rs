//! ATAES132A standard serial EEPROM operations and public identification.
//!
//! Model of the 16 user zones on a new synthetic part. An application
//! board can exclude zones from standard reads and writes with
//! `protected-zones`. INFO reports the synthetic device identity, chip
//! state, zero MAC count and NoAuth. BlockRead supports only the eight
//! public `serial` bytes (most significant first at F000h) and DeviceNum
//! (F01Ah). Standard reads cannot read configuration or key memory.
//! All other extended commands and configuration writes are refused.
//! Never load provisioned devices into this model. Writes complete at
//! STOP or CS release, without a busy delay. Snapshots include the array,
//! transaction, command and response. Reset retains the EEPROM contents.
//!
//! Register and protocol reference: Microchip [ATAES132A, Atmel-8914C](
//! https://ww1.microchip.com/downloads/en/DeviceDoc/atmel-8914-cryptoauth-ataes132a-datasheet.pdf),
//! §§5.1.2, 6.1–6.3, 7.4 and 7.12 and Appendices B–E, G, J–M and O.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use rsemu_bus::i2c::{self, Ack, Address, Direction, I2cBus, I2cSlave};
use rsemu_bus::spi::{self, ChipSelect, Format, SpiBus, SpiSlave};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::validate::{ClassSchema, PropSchema};
use rsemu_core::machine::{Bindings, Instance};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

/// Machine description class.
pub const CLASS_NAME: &str = "atmel.ataes132a";
const CAPACITY: usize = 4096;
const PAGE: usize = 32;
const BUFFER: usize = 64;
const DEFAULT_SERIAL: u64 = 1;
// Table O-2 gives the device number. The revision is synthetic.
const DEVICE_NUM: u8 = 0x0a;
const REVISION: u8 = 0;
const INFO: u8 = 0x0c;
const BLOCK_READ: u8 = 0x10;
const RESPONSE: u16 = 0xfe00;
const RESET_IO: u16 = 0xffe0;
const STATUS: u16 = 0xfff0;
const WEN: u8 = 1 << 1;
const CRCE: u8 = 1 << 4;
const RRDY: u8 = 1 << 6;
const EERR: u8 = 1 << 7;
const BOUNDARY: u8 = 2;
const DENIED: u8 = 4;
const BAD_ADDRESS: u8 = 8;
const PARSE: u8 = 0x50;
const WRITE: u8 = 2;
const READ: u8 = 3;
const WRDI: u8 = 4;
const RDSR: u8 = 5;
const WREN: u8 = 6;

// Appendix M. Count and packet bytes, MSB first, seed zero.
fn checksum(bytes: &[u8]) -> [u8; 2] {
    let mut crc = 0u16;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x8005 } else { 0 };
        }
    }
    crc.to_be_bytes()
}

#[derive(Debug, Default)]
struct Transfer {
    selected: bool,
    opcode: Option<u8>,
    /// Address bytes accepted so far.
    count: u8,
    high: u8,
    data: Vec<u8>,
    overrun: bool,
}

#[derive(Debug, Default)]
struct State {
    pointer: u16,
    status: u8,
    reply: Vec<u8>,
    offset: u8,
    transfer: Transfer,
    /// Survives STOP/CS between fragments of one command block.
    command: Vec<u8>,
    /// Appendix L.3. Power-up until a memory write or BlockRead.
    active: bool,
}

impl State {
    fn result(&mut self, code: u8) {
        self.respond(code, &[]);
    }

    fn respond(&mut self, code: u8, data: &[u8]) {
        self.status = RRDY | if code == 0 { 0 } else { EERR };
        self.offset = 0;
        self.reply.clear();
        self.reply
            .extend_from_slice(&[(data.len() + 4) as u8, code]);
        self.reply.extend_from_slice(data);
        self.reply.extend_from_slice(&checksum(&self.reply));
    }

    // §§6.1, G.2.7 and G.3.7. A partial or corrupt block has no return
    // code. IO reset clears the accumulation and rewinds the response.
    fn append_command(&mut self, transfer: &Transfer, serial: &[u8; 8]) {
        self.offset = 0;
        self.status = CRCE;
        let room = BUFFER - self.command.len();
        let n = room.min(transfer.data.len());
        self.command.extend_from_slice(&transfer.data[..n]);
        let count = usize::from(self.command[0]);
        if transfer.overrun || transfer.data[n..].iter().any(|&b| b != 0xff) {
            self.status |= EERR;
            return;
        }
        if count < 9 || self.command.len() < count {
            return;
        }
        let (packet, pad) = self.command.split_at(count);
        if pad.iter().any(|&b| b != 0xff) {
            self.status |= EERR;
            return;
        }
        let (body, crc) = packet.split_at(count - 2);
        if checksum(body) != crc {
            return;
        }
        // Only public, data-free commands are implemented. Never process
        // authentication, key operations or provisioning.
        let [_, opcode, 0, hi, lo, n_hi, n_lo] = *body else {
            self.result(PARSE);
            return;
        };
        let param = u16::from_be_bytes([hi, lo]);
        let length = u16::from_be_bytes([n_hi, n_lo]);
        match opcode {
            INFO if length == 0 => {
                let value = match param {
                    0 => [0; 2],    // MacCount
                    5 => [0xff; 2], // NoAuth
                    6 => [DEVICE_NUM, REVISION],
                    12 => {
                        if self.active {
                            [0; 2]
                        } else {
                            [0xff; 2]
                        }
                    }
                    _ => return self.result(PARSE),
                };
                self.respond(0, &value);
            }
            BLOCK_READ if (1..=32).contains(&length) => {
                self.active = true;
                if usize::from(param) % PAGE + usize::from(length) > PAGE {
                    self.result(BOUNDARY);
                } else if param == 0xf01a && length == 1 {
                    self.respond(0, &[DEVICE_NUM]);
                } else if (0xf000..0xf008).contains(&param) && param + length <= 0xf008 {
                    let at = usize::from(param - 0xf000);
                    self.respond(0, &serial[at..at + usize::from(length)]);
                } else {
                    self.result(BAD_ADDRESS);
                }
            }
            _ => self.result(PARSE),
        }
    }

    fn stage(&mut self, b: u8) {
        let t = &mut self.transfer;
        match t.count {
            0 => {
                t.high = b;
                t.count = 1;
            }
            1 => {
                self.pointer = u16::from_be_bytes([t.high, b]);
                t.count = 2;
            }
            _ => {
                if t.data.len() < BUFFER {
                    t.data.push(b);
                } else if self.pointer != RESPONSE || b != 0xff {
                    t.overrun = true;
                }
            }
        }
    }
}

#[derive(Debug)]
struct Part {
    user: Vec<u8>,
    protected: u16,
    serial: [u8; 8],
    state: State,
}

impl Part {
    fn new(protected: u16, serial: u64) -> Self {
        Self {
            user: vec![0xff; CAPACITY],
            protected,
            serial: serial.to_be_bytes(),
            state: State::default(),
        }
    }

    fn permitted(&self, at: u16) -> bool {
        at < CAPACITY as u16 && self.protected & (1 << (at >> 8)) == 0
    }

    fn peek(&self) -> u8 {
        let s = &self.state;
        match s.pointer {
            STATUS => s.status,
            RESPONSE if s.status & RRDY != 0 => {
                s.reply.get(usize::from(s.offset)).copied().unwrap_or(0xff)
            }
            at if self.permitted(at) => self.user[usize::from(at)],
            _ => 0xff,
        }
    }

    fn advance(&mut self) {
        let p = self.state.pointer;
        match p {
            STATUS => {}
            RESPONSE => {
                self.state.command.clear();
                self.state.offset = self.state.offset.saturating_add(1);
            }
            0..=0x0fff => {
                if !self.permitted(p) {
                    self.state.status = (self.state.status & WEN) | EERR;
                }
                self.state.pointer += 1;
            }
            // Reading past the final user zone never wraps.
            0x1000 => {}
            _ => self.state.status = (self.state.status & WEN) | EERR,
        }
    }

    fn finish(&mut self, spi: bool) {
        let t = core::mem::take(&mut self.state.transfer);
        match t.opcode {
            Some(WREN) => self.state.status |= WEN,
            Some(WRDI) => self.state.status &= !WEN,
            Some(WRITE) => {
                let enabled = !spi || self.state.status & WEN != 0;
                self.state.status &= !WEN;
                let n = t.data.len();
                let p = self.state.pointer;
                let start = usize::from(p);
                if n != 0 && (start < CAPACITY || (0xf000..0xf300).contains(&p)) {
                    self.state.active = true;
                }
                if n == 0 {
                    if spi {
                        self.state.result(PARSE);
                    }
                } else if p == RESET_IO && n <= PAGE && !t.overrun {
                    self.state.command.clear();
                    self.state.offset = 0;
                    self.state.status &= !CRCE;
                } else if p == RESPONSE {
                    self.state.append_command(&t, &self.serial);
                } else if start >= CAPACITY {
                    self.state.result(BAD_ADDRESS);
                } else if !enabled || !self.permitted(p) {
                    self.state.result(DENIED);
                } else if t.overrun || start % PAGE + n > PAGE {
                    self.state.result(BOUNDARY);
                } else {
                    self.user[start..start + n].copy_from_slice(&t.data[..n]);
                    self.state.pointer += n as u16;
                    self.state.result(0);
                }
            }
            None | Some(READ | RDSR) => {}
            Some(_) => self.state.result(PARSE),
        }
    }
}

#[derive(Debug)]
struct Target {
    address: u8,
    part: Mutex<Part>,
}

impl SpiSlave for Target {
    fn format(&self) -> Format {
        Format::DEFAULT
    }

    fn select(&self, selected: bool) {
        let mut part = self.part.lock();
        if selected == part.state.transfer.selected {
            return;
        }
        if selected {
            part.state.transfer = Transfer {
                selected: true,
                ..Transfer::default()
            };
        } else {
            part.finish(true);
        }
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let mut p = self.part.lock();
        if !p.state.transfer.selected {
            return 0xff;
        }
        match p.state.transfer.opcode {
            None => p.state.transfer.opcode = Some(mosi as u8),
            Some(RDSR) => return u32::from(p.state.status),
            Some(READ) if p.state.transfer.count == 2 => {
                let b = p.peek();
                p.advance();
                return u32::from(b);
            }
            Some(READ | WRITE) => p.state.stage(mosi as u8),
            _ => {}
        }
        0xff
    }

    fn peek(&self) -> u32 {
        let p = self.part.lock();
        match p.state.transfer.opcode {
            Some(RDSR) => u32::from(p.state.status),
            Some(READ) if p.state.transfer.count == 2 => u32::from(p.peek()),
            _ => 0xff,
        }
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        let mut p = self.part.lock();
        // A repeated START changes direction without committing staged data.
        let opcode = Some(if dir == Direction::Write { WRITE } else { READ });
        p.state.transfer = Transfer {
            selected: true,
            opcode,
            ..Transfer::default()
        };
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut p = self.part.lock();
        if p.state.transfer.opcode != Some(WRITE) {
            return Ack::Nack;
        }
        if p.state.transfer.count == 2 && (0xf000..0xf300).contains(&p.state.pointer) {
            p.state.active = true;
            p.state.result(BAD_ADDRESS);
            p.state.transfer.opcode = None;
            return Ack::Nack;
        }
        p.state.stage(byte);
        if p.state.transfer.count == 2
            && !matches!(p.state.pointer, 0..=0xfff | RESPONSE | RESET_IO | STATUS | 0xf000..=0xf2ff)
        {
            p.state.result(BAD_ADDRESS);
            p.state.transfer.opcode = None;
            return Ack::Nack;
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.part.lock().peek()
    }
    fn read_ack(&self, _ack: Ack) {
        self.part.lock().advance();
    }
    fn stop(&self) {
        self.part.lock().finish(false);
    }
    fn peek(&self) -> u8 {
        self.part.lock().peek()
    }
}

#[derive(Debug)]
enum Bus {
    Spi(Arc<SpiBus>, ChipSelect),
    I2c(Arc<I2cBus>),
}

/// ATAES132A user EEPROM attached to one serial bus.
#[derive(Debug)]
pub struct Ataes132a {
    target: Arc<Target>,
    bus: Bus,
}

impl Ataes132a {
    /// Configure a new, blank device on the named bus.
    ///
    /// # Errors
    ///
    /// Rejects an invalid address, chip select, interface or property.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let name = r.require_str("bus")?;
        let interface = r.or_enum("interface", "spi", &["spi", "i2c"])?;
        let serial = r.or("serial", DEFAULT_SERIAL)?;
        let protected = r.or_range("protected-zones", 0u64, 0..=65535)? as u16;
        let (cs, address) = if interface == "spi" {
            (
                r.or_range("cs", 0u64, 0..=spi::MAX_CHIP_SELECTS as u64 - 1)? as u8,
                0,
            )
        } else {
            (0, r.or_range("address", 0x50u64, 0..=0x7f)? as u8)
        };
        r.finish()?;
        let bus = if interface == "spi" {
            Bus::Spi(spi::buses::attach(props, name)?, ChipSelect(cs))
        } else {
            Bus::I2c(i2c::buses::attach(props, name)?)
        };
        Ok(Self::build(bus, address, protected, serial))
    }

    fn build(bus: Bus, address: u8, protected: u16, serial: u64) -> Self {
        Self {
            bus,
            target: Arc::new(Target {
                address,
                part: Mutex::with_rank(LockRank::DEVICE, Part::new(protected, serial)),
            }),
        }
    }

    fn attach(&self) -> Result<()> {
        match &self.bus {
            Bus::Spi(bus, cs) => bus.attach(*cs, self.target.clone()),
            Bus::I2c(bus) => bus.attach(self.target.clone()),
        }
    }
}

impl Device for Ataes132a {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }
    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.attach()
    }
    fn reset(&self, _kind: ResetKind) {
        self.target.part.lock().state = State::default();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let p = self.target.part.lock();
        let s = &p.state;
        let t = &s.transfer;
        w.write_bytes(&p.user)?;
        w.write_u16(s.pointer)?;
        w.write_u8(s.status)?;
        w.write_bytes(&s.reply)?;
        w.write_u8(s.offset)?;
        w.write_bool(t.selected)?;
        w.write_bool(t.opcode.is_some())?;
        w.write_u8(t.opcode.unwrap_or_default())?;
        w.write_u8(t.count)?;
        w.write_u8(t.high)?;
        w.write_bytes(&t.data)?;
        w.write_bool(t.overrun)?;
        w.write_bytes(&s.command)?;
        w.write_bool(s.active)?;
        w.write_u64(u64::from_be_bytes(p.serial))
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let user = r.read_bytes()?;
        let mut s = State {
            pointer: r.read_u16()?,
            status: r.read_u8()?,
            ..State::default()
        };
        let bad = || Error::State("invalid ATAES132A snapshot".into());
        let reply = r.read_bytes()?;
        if reply.len() > 12
            || (s.status & RRDY != 0
                && (reply.len() < 4
                    || reply[0] as usize != reply.len()
                    || checksum(&reply[..reply.len() - 2]) != reply[reply.len() - 2..]))
        {
            return Err(bad());
        }
        s.reply.extend_from_slice(reply);
        s.offset = r.read_u8()?;
        let t = &mut s.transfer;
        t.selected = r.read_bool()?;
        t.opcode = r.read_bool()?.then_some(r.read_u8()?);
        t.count = r.read_u8()?;
        t.high = r.read_u8()?;
        let staged = r.read_bytes()?;
        t.overrun = r.read_bool()?;
        let command = r.read_bytes()?;
        s.active = r.read_bool()?;
        let serial = r.read_u64()?.to_be_bytes();
        if user.len() != CAPACITY
            || t.count > 2
            || staged.len() > BUFFER
            || command.len() > BUFFER
            || r.remaining() != 0
        {
            return Err(bad());
        }
        t.data.extend_from_slice(staged);
        s.command.extend_from_slice(command);
        let mut p = self.target.part.lock();
        if p.serial != serial {
            return Err(bad());
        }
        p.user.copy_from_slice(user);
        p.state = s;
        Ok(())
    }
}
impl Instance for Ataes132a {}

/// Device class and board options.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 2,
    summary: "Microchip ATAES132A user EEPROM and public identification on SPI or I2C",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "serial bus name",
        },
        PropertySpec {
            name: "interface",
            kind: ValueKind::Str,
            required: false,
            summary: "spi (default) or i2c",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "I2C seven-bit address (default 0x50)",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "SPI chip select (default 0)",
        },
        PropertySpec {
            name: "serial",
            kind: ValueKind::Uint,
            required: false,
            summary: "synthetic eight-byte public serial number (default 1)",
        },
        PropertySpec {
            name: "protected-zones",
            kind: ValueKind::Uint,
            required: false,
            summary: "bitmap of user zones inaccessible by standard commands",
        },
    ],
    construct: |p| Ok(Box::new(Ataes132a::new(p)?)),
};
pub(super) fn register(r: &mut rsemu_core::Registry) -> Result<()> {
    r.add(&CLASS)
}
pub(super) fn bind(b: &mut Bindings) -> Result<()> {
    b.bind(CLASS_NAME, |p| Ok(Arc::new(Ataes132a::new(p)?)))
}
pub(super) fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("interface", ValueKind::Str).values(&["spi", "i2c"]))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, spi::MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("serial", ValueKind::Uint))
        .prop(PropSchema::new("protected-zones", ValueKind::Uint).range(0, 65535))
}

// v1 ended with a length-prefixed fixed 32-byte transfer buffer and a
// saturated byte count. Preserve any partial page and its overflow.
pub(crate) fn migrations(steps: &mut rsemu_core::state::Migrations) -> Result<()> {
    steps.register(CLASS_NAME, 1, |r, out| {
        let bad = || Error::State("invalid v1 ATAES132A snapshot".into());
        let prefix = r.remaining().checked_sub(8 + PAGE + 1).ok_or_else(bad)?;
        out.extend_from_slice(r.take(prefix)?);
        let data = r.read_bytes()?;
        let used = usize::from(r.read_u8()?);
        if data.len() != PAGE || used > PAGE + 1 {
            return Err(bad());
        }
        out.write_bytes(&data[..used.min(PAGE)])?;
        out.write_bool(used > PAGE)?;
        out.write_bytes(&[])?;
        out.write_bool(false)?;
        out.write_u64(DEFAULT_SERIAL)
    })
}

#[cfg(test)]
mod tests;
