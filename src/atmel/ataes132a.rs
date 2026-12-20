//! ATAES132A standard serial EEPROM operations.
//!
//! Model of the 16 user zones on a new synthetic part. An application
//! board can exclude zones from standard reads and writes with
//! `protected-zones`. Keys, configuration, authentication and extended
//! commands are unavailable. Attempts to use them fail. Never load
//! provisioned devices into this model. Writes complete at STOP or CS
//! release, without a busy delay. Snapshots own the array and partial
//! transaction. A reset discards the latter.
//!
//! Register and protocol reference: Microchip [ATAES132A, Atmel-8914C](
//! https://ww1.microchip.com/downloads/en/DeviceDoc/atmel-8914-cryptoauth-ataes132a-datasheet.pdf),
//! §§6.1–6.3 and Appendices B–D, G, J, K and M.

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
const RESPONSE: u16 = 0xfe00;
const RESET_IO: u16 = 0xffe0;
const STATUS: u16 = 0xfff0;
const WEN: u8 = 1 << 1;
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

// Four-byte response to a standard EEPROM write (Table D-4). The
// checksum covers the length and return code, MSB first, seed zero.
fn response(result: u8) -> [u8; 4] {
    let mut crc = 0u16;
    for byte in [4, result] {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x8005 } else { 0 };
        }
    }
    let [hi, lo] = crc.to_be_bytes();
    [4, result, hi, lo]
}

#[derive(Debug, Default)]
struct Transfer {
    selected: bool,
    opcode: Option<u8>,
    /// Address bytes accepted so far.
    count: u8,
    high: u8,
    data: [u8; PAGE],
    /// Saturates one past a full page so an overlong transfer cannot wrap.
    used: u8,
}

#[derive(Debug, Default)]
struct State {
    pointer: u16,
    status: u8,
    reply: [u8; 4],
    offset: u8,
    transfer: Transfer,
}

impl State {
    fn result(&mut self, code: u8) {
        self.status = RRDY | if code == 0 { 0 } else { EERR };
        self.offset = 0;
        self.reply = response(code);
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
                if let Some(dst) = t.data.get_mut(usize::from(t.used)) {
                    *dst = b;
                }
                t.used = (t.used + 1).min(PAGE as u8 + 1);
            }
        }
    }
}

#[derive(Debug)]
struct Part {
    user: Vec<u8>,
    protected: u16,
    state: State,
}

impl Part {
    fn new(protected: u16) -> Self {
        Self {
            user: vec![0xff; CAPACITY],
            protected,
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
            RESPONSE => self.state.offset = self.state.offset.saturating_add(1),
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
                let n = usize::from(t.used);
                let p = self.state.pointer;
                let start = usize::from(p);
                if n == 0 {
                    if spi {
                        self.state.result(PARSE);
                    }
                } else if p == RESET_IO && n <= PAGE {
                    self.state.offset = 0;
                } else if p == RESPONSE {
                    // Extended commands are never acknowledged as executed.
                    self.state.result(PARSE);
                } else if start >= CAPACITY {
                    self.state.result(BAD_ADDRESS);
                } else if !enabled || !self.permitted(p) {
                    self.state.result(DENIED);
                } else if start % PAGE + n > PAGE {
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
        p.state.stage(byte);
        if p.state.transfer.count == 2
            && !matches!(p.state.pointer, 0..=0xfff | RESPONSE | RESET_IO | STATUS)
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
        Ok(Self::build(bus, address, protected))
    }

    fn build(bus: Bus, address: u8, protected: u16) -> Self {
        Self {
            bus,
            target: Arc::new(Target {
                address,
                part: Mutex::with_rank(LockRank::DEVICE, Part::new(protected)),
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
        w.write_u8(t.used)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let user = r.read_bytes()?;
        let mut s = State {
            pointer: r.read_u16()?,
            status: r.read_u8()?,
            ..State::default()
        };
        let bad = || Error::State("invalid ATAES132A snapshot".into());
        s.reply = r.read_bytes()?.try_into().map_err(|_| bad())?;
        s.offset = r.read_u8()?;
        let t = &mut s.transfer;
        t.selected = r.read_bool()?;
        t.opcode = r.read_bool()?.then_some(r.read_u8()?);
        t.count = r.read_u8()?;
        t.high = r.read_u8()?;
        t.data = r.read_bytes()?.try_into().map_err(|_| bad())?;
        t.used = r.read_u8()?;
        if user.len() != CAPACITY || t.count > 2 || t.used > PAGE as u8 + 1 {
            return Err(bad());
        }
        let mut p = self.target.part.lock();
        p.user.copy_from_slice(user);
        p.state = s;
        Ok(())
    }
}
impl Instance for Ataes132a {}

/// Device class and board options.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "Microchip ATAES132A standard user EEPROM on SPI or I2C",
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
        .prop(PropSchema::new("protected-zones", ValueKind::Uint).range(0, 65535))
}

#[cfg(test)]
mod tests;
