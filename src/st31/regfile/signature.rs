//! Sign the SC000 instruction and data streams. Both accumulators take
//! bits least significant first into a left-shifting CRC-16 (0x1021).
//! The values are the live CRC registers, with no output transformation.

use rsemu_core::error::{Error, Result};
use rsemu_core::state::{ChunkReader, ChunkWriter, Migrations, Sink, Source};
use rsemu_core::sync::{AtomicU32, Ordering};
use rsemu_cpu_arm::v7m::observe::{Event, Observer};
use rsemu_cpu_arm::v7m::sys::Exception;

use super::{CS, Regs};

const CTRL: usize = 2;
const STATUS: usize = 3;
const CODE: usize = 4;
const GLOBAL: usize = 5;
const DATA: usize = 6;

const CTRL_INSTRUCTION: u32 = 1;
const CTRL_GLOBAL: u32 = 2;
const CTRL_DATA: u32 = 4;
const CTRL_PAUSE: u32 = 1 << 4;
const CS_INT: u32 = 1;

const OFF: u32 = u32::MAX;
const ENABLING: u32 = OFF - 1;

/// The enabling store's IPSR. Changes while holding the register lock.
/// The CPU can test the disabled case without taking that lock.
pub(super) struct Owner(AtomicU32);

impl Owner {
    pub(super) fn new() -> Self {
        Self(AtomicU32::new(OFF))
    }

    pub(super) fn enable(&self) {
        self.0.store(ENABLING, Ordering::Release);
    }

    pub(super) fn disable(&self) {
        self.0.store(OFF, Ordering::Release);
    }

    pub(super) fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u32(self.0.load(Ordering::Relaxed))
    }

    pub(super) fn restore(&self, values: &mut [u32], r: &mut ChunkReader<'_>) -> Result<()> {
        let mut incoming = [0; DATA + 1];
        if values.len() != incoming.len() {
            return Err(Error::State("invalid ST31 signature layout".into()));
        }
        for (i, (value, spec)) in incoming.iter_mut().zip(CS.regs).enumerate() {
            *value = r.read_u32()?;
            let mask = if i == 0 { 1 } else { spec.rw | spec.rc };
            if *value & !mask != 0 {
                return Err(Error::State("invalid ST31 signature register".into()));
            }
        }
        let enabled = incoming[0] != 0;
        let owner = r.read_u32()?;
        if (owner != OFF) != enabled
            || (enabled && owner != ENABLING && owner >= Exception::COUNT as u32)
        {
            return Err(Error::State("invalid ST31 signature context".into()));
        }
        values.copy_from_slice(&incoming);
        self.0.store(owner, Ordering::Release);
        Ok(())
    }
}

fn crc(mut state: u32, mut input: u32, bits: u32) -> u32 {
    for _ in 0..bits {
        let feedback = ((state >> 15) ^ input) & 1;
        state = (state << 1) & 0xffff;
        if feedback != 0 {
            state ^= 0x1021;
        }
        input >>= 1;
    }
    state
}

impl Observer for Regs {
    fn active(&self) -> bool {
        self.cs_owner.0.load(Ordering::Acquire) != OFF && !self.common.parked()
    }

    fn observe(&self, event: Event) {
        let mut regs = self.values.lock();
        let mut owner = self.cs_owner.0.load(Ordering::Relaxed);
        if owner == OFF || self.common.parked() {
            return;
        }
        let exception = match event {
            Event::Instruction { exception, .. } | Event::Data { exception, .. } => exception,
            Event::Exception(_) => {
                regs[STATUS] |= CS_INT;
                return;
            }
        };
        if owner == ENABLING {
            // The instruction callback precedes the store, the data
            // callback follows it. Capture the context here and omit
            // the enabling store's data. A host write has no callback,
            // so the next instruction supplies its context directly.
            owner = u32::from(exception.0);
            self.cs_owner.0.store(owner, Ordering::Release);
            if matches!(event, Event::Data { write: true, .. }) {
                return;
            }
        }
        let ctrl = regs[CTRL];
        if owner != u32::from(exception.0) || ctrl & CTRL_PAUSE != 0 {
            return;
        }
        match event {
            Event::Instruction {
                first,
                second,
                conditional_branch,
                ..
            } if ctrl & CTRL_DATA == 0 || ctrl & CTRL_INSTRUCTION != 0 => {
                if conditional_branch {
                    if ctrl & CTRL_GLOBAL != 0 {
                        regs[GLOBAL] = regs[GLOBAL].wrapping_add(regs[CODE]);
                        regs[CODE] = 0xffff;
                    }
                } else if let Some(second) = second {
                    // The first halfword occupies the high half.
                    let word = u32::from(first) << 16 | u32::from(second);
                    regs[CODE] = crc(regs[CODE], word, 32);
                } else {
                    regs[CODE] = crc(regs[CODE], u32::from(first), 16);
                }
            }
            Event::Data { value, width, .. } if ctrl & CTRL_DATA != 0 => {
                // Assume loads and stores contribute exactly the bits
                // transferred, with no sign extension or padding.
                regs[DATA] = crc(regs[DATA], value, width.bits());
            }
            _ => {}
        }
    }
}

/// Before execution was connected, a snapshot held only the registers.
/// Treat a previously enabled unit as belonging to Thread mode.
pub(crate) fn migrations(steps: &mut Migrations) -> Result<()> {
    steps.register(CS.class, 1, |r, out| {
        let enabled = r.read_u32()?;
        out.write_u32(enabled)?;
        out.extend_from_slice(r.take(r.remaining())?);
        out.write_u32(if enabled & 1 != 0 { 0 } else { OFF })
    })
}
