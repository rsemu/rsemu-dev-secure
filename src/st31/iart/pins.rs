//! ISO/IEC 7816-3 contact signalling. The data slots below hold electrical
//! levels in transmission order. Convert the byte at the shifter boundary.
//! Each character latches its format, including across T=0 repetitions.

use super::{State, ctrl, stat};
use rsemu_core::error::{Error, Result};
use rsemu_core::state::{Sink, Source};

#[derive(Debug, Clone, Copy)]
struct Format {
    control: u8,
    etu: u32,
}

impl Format {
    fn latch(s: &State) -> Self {
        Self {
            control: s.ctrl as u8,
            etu: s.etu() as u32,
        }
    }

    fn inverse(self) -> bool {
        u32::from(self.control) & ctrl::CONV != 0
    }

    fn parity(self) -> bool {
        u32::from(self.control) & ctrl::NO_PARITY == 0
    }

    fn reply(self) -> bool {
        u32::from(self.control) & (ctrl::NO_PARITY | ctrl::STOP_BIT | ctrl::NO_REPLY) == 0
    }

    fn bits(self) -> u8 {
        10 + u8::from(self.parity()) + u8::from(u32::from(self.control) & ctrl::STOP_BIT == 0)
    }

    // Reversing and complementing eight bits preserves the parity of
    // their population count. Inverse convention also inverts the pad.
    fn parity_level(self, data: u8) -> bool {
        (data.count_ones() & 1 != 0) ^ self.inverse()
    }

    fn save(self, out: &mut impl Sink) -> Result<()> {
        out.write_u8(self.control)?;
        out.write_u32(self.etu)
    }

    fn load<'a>(r: &mut impl Source<'a>) -> Result<Self> {
        let f = Self {
            control: r.read_u8()?,
            etu: r.read_u32()?,
        };
        if !(4..=2047).contains(&f.etu) {
            return Err(Error::State("invalid IART character duration".into()));
        }
        Ok(f)
    }
}

#[derive(Debug, Clone, Copy)]
struct Frame {
    format: Format,
    start: u64,
    /// Next event, in half-ETUs. Zero starts a deferred transmission.
    next: u8,
    /// Reader requested a repeat, or card is requesting one.
    repeat: bool,
}

impl Frame {
    fn at(self, half: u8) -> u64 {
        self.start
            .saturating_add(u64::from(half) * u64::from(self.format.etu) / 2)
    }

    fn end(self) -> u64 {
        self.at(self.format.bits() * 2)
    }
}

#[derive(Debug, Default, Clone)]
pub(super) struct Pins {
    active: Option<Frame>,
    retry: Option<Format>,
}

impl Pins {
    pub(super) fn next(&self) -> Option<u64> {
        let f = self.active?;
        (f.next < f.format.bits() * 2).then(|| f.at(f.next))
    }

    pub(super) fn save(&self, out: &mut impl Sink) -> Result<()> {
        out.write_bool(self.active.is_some())?;
        if let Some(f) = self.active {
            f.format.save(out)?;
            out.write_u64(f.start)?;
            out.write_u8(f.next)?;
            out.write_bool(f.repeat)?;
        }
        out.write_bool(self.retry.is_some())?;
        if let Some(format) = self.retry {
            format.save(out)?;
        }
        Ok(())
    }

    pub(super) fn load<'a>(r: &mut impl Source<'a>) -> Result<Self> {
        let mut pins = Pins::default();
        if r.read_bool()? {
            let format = Format::load(r)?;
            let f = Frame {
                format,
                start: r.read_u64()?,
                next: r.read_u8()?,
                repeat: r.read_bool()?,
            };
            if f.next > format.bits() * 2 {
                return Err(Error::State("invalid IART sampling position".into()));
            }
            pins.active = Some(f);
        }
        if r.read_bool()? {
            pins.retry = Some(Format::load(r)?);
        }
        Ok(pins)
    }
}

impl State {
    pub(super) fn start_rx_pin(&mut self) {
        if self.shifter.is_some() || self.rx_frame.is_some() {
            return;
        }
        let format = self
            .pins
            .retry
            .take()
            .unwrap_or_else(|| Format::latch(self));
        let f = Frame {
            format,
            start: self.tick,
            next: 1,
            repeat: false,
        };
        self.pins.active = Some(f);
        self.rx_frame = Some((0, f.end()));
        self.wake = true;
        self.cwt_at = None;
    }

    pub(super) fn start_tx_pin(&mut self, start: u64) {
        let format = Format::latch(self);
        self.pins.active = Some(Frame {
            format,
            start,
            next: u8::from(start <= self.tick),
            repeat: false,
        });
    }

    pub(super) fn push_pull(&self) -> bool {
        self.ctrl & ctrl::PUSH_PULL_EN != 0
            && self.shifter.is_some()
            && self.pins.active.is_some_and(|f| {
                let stop = if f.format.parity() { 20 } else { 18 };
                (f.start..f.at(stop)).contains(&self.tick)
            })
    }

    pub(super) fn pin_high(&self) -> bool {
        let Some(f) = self.pins.active else {
            return true;
        };
        if self.tick < f.start {
            return true;
        }
        if let Some((b, _)) = self.shifter {
            let slot = (self.tick - f.start) / u64::from(f.format.etu);
            match slot {
                0 => false,
                1..=8 => b & (1 << (slot - 1)) != 0,
                9 if f.format.parity() => f.format.parity_level(b),
                _ => true,
            }
        } else {
            !f.repeat
        }
    }

    /// Even half-ETUs change TX levels. Odd half-ETUs sample the line.
    pub(super) fn sample_pin(&mut self) {
        let Some(f) = self.pins.active.as_mut() else {
            return;
        };
        let half = f.next;
        f.next += 1;
        if half & 1 == 0 {
            return;
        }
        let slot = half / 2;
        let high = self.io_in;
        if let Some((b, _)) = self.rx_frame.as_mut() {
            match slot {
                0 if high => {
                    // A pulse shorter than half a start bit.
                    self.rx_frame = None;
                    self.pins.active = None;
                }
                0 => {}
                1..=8 => *b |= u8::from(high) << (slot - 1),
                9 if f.format.parity() => {
                    if high != f.format.parity_level(*b) {
                        self.flags |= stat::PAR_ERR;
                        self.pins.retry = f.format.reply().then_some(f.format);
                    }
                }
                _ if self.pins.retry.is_some() => {
                    // Low for 1.5 ETUs from the middle of the first stop bit.
                    f.repeat = true;
                }
                _ if !high => self.flags |= stat::FRM_ERR,
                _ => {}
            }
        } else if slot >= 10 && f.format.reply() && !high {
            self.flags |= stat::TX_ERR;
            f.repeat = true;
        }
    }

    pub(super) fn received(&mut self, b: u8) -> Option<u8> {
        let Some(f) = self.pins.active.take() else {
            return Some(b);
        };
        if f.repeat && self.buffered() {
            return None;
        }
        Some(if f.format.inverse() {
            !b.reverse_bits()
        } else {
            b
        })
    }

    /// A repeat owns the same shifter until a complete character succeeds.
    /// Neither the transmit buffer index nor the extra guard time advances.
    pub(super) fn retry_tx(&mut self, b: u8, end: u64) -> bool {
        let Some(mut f) = self.pins.active.take() else {
            return false;
        };
        if !f.repeat || !self.running() {
            return false;
        }
        f.start = end.saturating_add(3 * u64::from(f.format.etu));
        f.next = 0;
        f.repeat = false;
        self.shifter = Some((b, f.end()));
        self.pins.active = Some(f);
        true
    }
}
