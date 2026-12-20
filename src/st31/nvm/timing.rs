//! Busy time at nominal high energy. The controller counts CPU clock ticks
//! at the rate selected when the store is accepted. A subsequent rate
//! change affects the duration of the ticks still pending.

use alloc::sync::Arc;
use rsemu_core::clock::Rational;
use rsemu_core::error::Result;
use rsemu_core::sync::{LockRank, Mutex};

use super::{BLOCK, PAGE};
use crate::st31::clocks::Tree;

enum Rate {
    Fixed(Rational),
    Selected(Arc<Tree>),
}

pub(super) struct Timing {
    rate: Mutex<Rate>,
    byte_us: u32,
    program_us: u32,
    erase_us: u32,
    block_us: u32,
}

impl Timing {
    pub(super) fn new(reader: &mut rsemu_core::props::Reader<'_>) -> Result<Self> {
        Ok(Self {
            rate: Mutex::with_rank(LockRank::DEVICE, Rate::Fixed(Rational::ONE)),
            byte_us: reader.or("byte-program-us", 10)?,
            program_us: reader.or("page-program-us", 530)?,
            erase_us: reader.or("page-erase-us", 1650)?,
            block_us: reader.or("block-erase-us", 2800)?,
        })
    }

    pub(super) fn set_rate(&self, rate: Rational, tree: Option<Arc<Tree>>) {
        *self.rate.lock() = tree.map_or(Rate::Fixed(rate), Rate::Selected);
    }

    fn ticks(&self, us: u64) -> u64 {
        let rate = match &*self.rate.lock() {
            Rate::Fixed(rate) => *rate,
            Rate::Selected(tree) => tree.cpu_rate(),
        };
        (u128::from(us) * u128::from(rate.num()))
            .div_ceil(1_000_000 * u128::from(rate.den()))
            .min(u128::from(u64::MAX)) as u64
    }

    pub(super) fn erase(&self, len: u64) -> u64 {
        match len {
            PAGE => self.ticks(self.erase_us.into()),
            BLOCK => self.ticks(self.block_us.into()),
            _ => 0, // Sector timing is unknown.
        }
    }

    pub(super) fn program(&self, page: bool, offset: u64, len: usize) -> u64 {
        if !page {
            return self.ticks(u64::from(self.byte_us) * len as u64);
        }
        // A page transfer arrives in separate bus writes. Charge each
        // span its share of one rounded page time, independent of width.
        let ticks = u128::from(self.ticks(self.program_us.into()));
        let start = u128::from(offset % PAGE);
        let boundary = |n: u128| (n * ticks).div_ceil(u128::from(PAGE));
        (boundary(start + len as u128) - boundary(start)) as u64
    }
}
