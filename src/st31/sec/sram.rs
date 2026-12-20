//! User SRAM behind the ST31 memory controller. The existing ram object
//! owns the bytes and its snapshot. SEC keeps one validity bit per byte.
//! Intercept reads in the address space so instruction fetches, stacking
//! and service accesses all see the same state.

use super::{Regs, icr};
use alloc::{boxed::Box, sync::Arc, vec};
use rsemu_core::error::{BusError, Error, Result};
use rsemu_core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, RamStore};

pub(super) const SIZE: u64 = 10 * 1024;
const MAP_LEN: usize = SIZE as usize / 8;

pub(super) struct Sram {
    data: Arc<RamStore>,
    valid: Box<[u8]>,
}

impl Sram {
    pub(super) fn new(data: Arc<RamStore>) -> Self {
        Self {
            data,
            valid: vec![0; MAP_LEN].into_boxed_slice(),
        }
    }

    pub(super) fn reset(&mut self) {
        // Binding checks the size. No previous guest data survives a reset.
        self.data.fill(0, SIZE, 0).expect("10 KiB ST31 SRAM");
        self.valid.fill(0);
    }

    pub(super) fn bitmap(&self) -> &[u8] {
        if self.valid.iter().all(|b| *b == u8::MAX) {
            &[]
        } else {
            &self.valid
        }
    }

    pub(super) fn restore(&mut self, map: &[u8]) -> Result<()> {
        match map.len() {
            0 => self.valid.fill(u8::MAX),
            MAP_LEN => self.valid.copy_from_slice(map),
            _ => return Err(Error::State("invalid ST31 SRAM validity map".into())),
        }
        Ok(())
    }
}

#[derive(Debug)]
pub(super) struct Window(pub(super) Arc<Regs>);

impl MemOps for Window {
    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
    }

    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let invalid = {
            let guard = self.0.sram.lock();
            let ram = guard.as_ref().ok_or(BusError::BadAccess)?;
            ram.data.read_at(offset, dst)?;
            let start = offset as usize;
            !attrs.debug
                && (start..start + dst.len()).any(|i| ram.valid[i / 8] & (1 << (i % 8)) == 0)
        };
        if invalid {
            // The alarm can reset this very memory. With the RAM lock
            // released, date the reaction at the faulting access and
            // tell the scheduler about any new safe-state deadline.
            dst.fill(0);
            self.0.sync(attrs);
            self.0.event(icr::RAM_PAR_ERR);
            self.0.lazy.settle(self.0.next_event_tick());
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _: MemAttrs) -> MemResult {
        let mut guard = self.0.sram.lock();
        let ram = guard.as_mut().ok_or(BusError::BadAccess)?;
        ram.data.write_at(offset, src)?;
        let start = offset as usize;
        for i in start..start + src.len() {
            ram.valid[i / 8] |= 1 << (i % 8);
        }
        Ok(())
    }
}
