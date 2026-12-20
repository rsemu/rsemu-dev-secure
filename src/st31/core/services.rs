//! OS-facing services of the stand-in system area.
//!
//! The offsets here are part of the guest ABI. No ROM image or device-specific
//! configuration record is needed. A board that supplies an image executes
//! its own instructions instead (see the guard in `Core::service`).

use super::{Core, FCTL, FLASH_END, FLASH_START, SYS, Source, Width};
use crate::st31::rom::ROM_BYTES;
use rsemu_core::error::{Error, Result};
use rsemu_core::state::{Sink, Source as Reader};

const RAM_START: u32 = 0x2000_0000;
const RAM_END: u32 = RAM_START + 10 * 1024;
const FSTAT: u32 = FCTL as u32 + 4;
const FCFG: u32 = FCTL as u32 + 8;
pub(super) const BUSY: u32 = 0x20;
const REFUSED: u32 = 0x80;
const INFO_BYTES: usize = 0x70;

/// The flash driver's own state. It lives outside the guest's RAM in the
/// stand-in. Program and erase wait in the synthetic system area, with
/// the callback's return path on the guest stack.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Driver {
    profile: u8,
    transfer_copy: u32,
    delay_callback: u32,
}

impl Driver {
    pub(super) fn save(&self, out: &mut impl Sink) -> Result<()> {
        out.write_u8(self.profile)?;
        out.write_u32(self.transfer_copy)?;
        out.write_u32(self.delay_callback)
    }

    pub(super) fn load<'a>(r: &mut impl Reader<'a>) -> Result<Self> {
        let profile = r.read_u8()?;
        if profile > 8 {
            return Err(Error::State("invalid ST31 flash profile".into()));
        }
        Ok(Self {
            profile,
            transfer_copy: r.read_u32()?,
            delay_callback: r.read_u32()?,
        })
    }
}

fn ram_range(at: u32, bytes: u32) -> bool {
    at >= RAM_START && at.checked_add(bytes).is_some_and(|end| end <= RAM_END)
}

impl Core {
    /// Guest Thumb code may be in user flash, RAM or the readable ROM.
    /// An unset or unusable pointer leaves the plain polling path in place.
    pub(super) fn delay_callback(&self) -> Option<u32> {
        let ptr = self.driver.lock().delay_callback;
        let pc = ptr & !1;
        (ptr & 1 != 0
            && ((FLASH_START..FLASH_END).contains(&pc)
                || ram_range(pc, 2)
                || u64::from(pc) < ROM_BYTES))
            .then_some(ptr)
    }

    /// None keeps the guest at its wait until the requested bit is set.
    pub(super) fn os_service(&self, slot: u32, [a, b, c]: [u32; 3]) -> Option<u32> {
        Some(match slot {
            0 => {
                self.driver.lock().transfer_copy = a;
                0
            }
            1 => {
                self.config(0x40, if a == 0 { 0 } else { 0x40 });
                self.flash_status()
            }
            2 => self.flash_status(),
            3 => self.erase(a, 64, 2, false),
            4 => self.erase(a, 256, 0x12, false),
            5 => self.erase(a, 0x8000, 2, true),
            6 => self.program(Source::Memory(a), b, c),
            7 => self.program(Source::Memory(a), 64, b & !63),
            8 => self.program(Source::Bytes(a.to_le_bytes().to_vec()), 4, b),
            9 => self.program(Source::Bytes(alloc::vec![a as u8]), 1, b),
            10 => {
                // Inclusive sector indices. Healthy synthetic flash has no
                // marginal cells, so no failing address or status to report.
                if a & 0xff > a >> 8 || a >> 8 >= 10 || !ram_range(b, 4) || !ram_range(c, 4) {
                    return Some(0);
                }
                self.write(b.into(), Width::U32, 0);
                self.write(c.into(), Width::U32, 0);
                1
            }
            11 => {
                // Acknowledge a previous scan without starting another.
                self.write(FCTL + 0x10, Width::U32, 1);
                self.write(FCTL + 0x10, Width::U32, 0);
                0
            }
            12 if a <= 8 => {
                self.driver.lock().profile = a as u8;
                0
            }
            12 => 1,
            13 => u32::from(self.driver.lock().profile),
            16 => {
                self.driver.lock().delay_callback = a;
                0
            }
            17..=19 => {
                if self.read(FSTAT, Width::U32)? & a == 0 {
                    return None;
                }
                0
            }
            20 => {
                self.config(0xa0, a);
                0
            }
            22 => self.system_info(a),
            // An unavailable operation must not claim to have succeeded.
            _ => REFUSED,
        })
    }

    fn config(&self, mask: u32, value: u32) {
        if let Some(old) = self.read(FCFG, Width::U32) {
            self.write(FCFG.into(), Width::U32, (old & !mask) | (value & mask));
        }
    }

    pub(super) fn flash_status(&self) -> u32 {
        match self.read(FSTAT, Width::U32) {
            Some(s) if s & 0x40 != 0 => s & 0x288,
            Some(_) => BUSY,
            None => REFUSED,
        }
    }

    /// Build a fixed-size little-endian record from this board's traceability
    /// bytes, synthetic identification and the memory map in st31h320-chip.
    fn system_info(&self, dest: u32) -> u32 {
        if dest == 0 {
            return INFO_BYTES as u32;
        }
        if !ram_range(dest, INFO_BYTES as u32) {
            return REFUSED;
        }
        let mut info = [0u8; INFO_BYTES];
        for i in 0..24 {
            let Some(byte) = self.read(SYS + i, Width::U8) else {
                return REFUSED;
            };
            info[0x35 + i as usize] = byte as u8;
        }
        info.copy_within(0x35..0x3d, 0);
        let product = u16::from_be_bytes([info[0x3c], info[0x3d]]);
        info[8..10].copy_from_slice(&product.to_le_bytes());
        info[10..12].copy_from_slice(&product.to_le_bytes());
        info[12..15].copy_from_slice(&[0x44, 0x41, 0x40]);
        info[0x14..0x17].copy_from_slice(b"NB0");
        info[0x18..0x1b].copy_from_slice(b"NB0");
        // No area owners or entry points are assigned on the synthetic chip.
        info[0x4d..0x51].fill(0xff);
        info[0x54..0x64].fill(0xff);
        for (at, value) in [
            (0x10, 0x0200_0102),
            (0x1c, RAM_START),
            (0x20, RAM_END - 1),
            (0x24, FLASH_START),
            (0x28, FLASH_END - 1),
            (0x2c, FLASH_START),
            (0x30, 0x0010_007f),
            (0x64, self.read(RAM_START + 0x1c4, Width::U32).unwrap_or(0)),
            (0x68, self.read(RAM_START + 0x1c8, Width::U32).unwrap_or(0)),
        ] {
            info[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        for (i, byte) in info.into_iter().enumerate() {
            self.write(u64::from(dest) + i as u64, Width::U8, byte.into());
        }
        INFO_BYTES as u32
    }
}
