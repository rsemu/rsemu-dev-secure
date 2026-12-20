//! The ST31 non-volatile memory and its controller, `st31.nvm`.
//!
//! # The arrays
//!
//! | Region | Address | Size | |
//! | --- | --- | --- | --- |
//! | `flash` | `0x0010_0000` | 320 KiB | user flash: OTP (`0x00`–`0x7F`), safe-state pages, then code and data. The `image` slot |
//! | `sys` | `0x0080_0000` | 28 KiB | the vendor read-only area (traceability) and system flash. The `sys-image` slot, or — without one — the stand-in [`sysarea`](super::sysarea) builds; read-only |
//! | `protected` | `0x0080_7000` | `0xF80` | read-protected: any access is a bad address (observed) |
//! | `otp` | `0x0080_7F80` | 128 B | vendor OTP: readable, programmable through the controller. The optional `otp-image` slot, erased (`0xFF`) without one |
//!
//! `docs/platforms/st31h320.md`, "Memory map" and "Flash". Flash is 64-byte pages,
//! erased to `0xFF`; programming can only clear bits.
//!
//! With `cpu-hz` above 15 MHz, the user and system flash arrays add one
//! wait state to each data read and each instruction halfword fetched.
//! The core charges the base cycle. The NVM clock must be the CPU clock.
//! With no frequency specified, both arrays use their direct memory paths.
//!
//! # The controller
//!
//! The registers at `0x4000_2400` are "driver-owned" in the hardware notes:
//! nothing documents them, and the vendor ROM's flash services are their only
//! client. The model below is what those services need, worked out from the
//! readable ROM's code (every step of it read from the disassembly of a
//! user-readable ROM dump; the bit names are ours):
//!
//! | Offset | Name | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `FCTL` | 0 | `[0]` program, `[1]` erase, `[3]` chained page write, `[4]` block (with erase), `[7]` unknown |
//! | `0x04` | `FSTAT` | `0x41` | `[6]` ready, `[3]`/`[7]`/`[9]` errors; writing 0 to bits 3, 5, 7, 8, 9 clears them |
//! | `0x08` | `FCFG` | `0x22` | timing/read mode; stored |
//! | `0x0C` | `NVM_PROTECT` | 0 | set-only sector protection (documented) |
//! | `0x10` | `FSOP` | `0x480` | a multi-sector scan firmware has not been seen to start |
//! | `0x14` | `FSRES` | 0 | its result |
//! | `0x18` | `FSADDR` | 0 | its start address |
//!
//! Reset values are what the ST31H320 reads at runtime (observed). `0x1C` is a
//! bad address (observed).
//!
//! The protocol is "mode bit, then an ordinary store":
//!
//! * with `FCTL[1]` (erase), a store anywhere in a page erases it to `0xFF` —
//!   the 256-byte block with `FCTL[4]`, the 32 KiB sector with `FAUX[7]`;
//! * with `FCTL[0]` (program), each byte stored is ANDed into flash;
//! * a store with neither is not a flash operation: it is reported as a bad
//!   address. (What silicon does is unknown; the ROM never does it.)
//!
//! Accepted stores change the array immediately. With a clock attached,
//! `FSTAT[6]` stays low for the combined program or erase time. Successive
//! stores extend that interval. Debug writes and rejected operations cost
//! no time. Sector erases remain synchronous. No interrupt is raised: the ROM
//! masks IRQ 4 around every operation, and firmware has been seen to treat
//! any unexpected interrupt as fatal. The sector scan sets
//! `FSTAT[5]` ("done, clean") when started and is acknowledged by `FSOP[0]`.
//!
//! `FAUX`, at `0x4000_1400` outside the documented map, is a single register
//! the ROM sets bit 7 of around a sector erase and bit 4 of from a system-flash
//! helper; it is the `faux` region and is only stored.
//!
//! **Protection.** A store into the vendor area or system flash raises the
//! NVM-protect event (`nvm-err`, to `st31.sec`: `SEC_ICR.NVM_PROTECT_ERR`
//! and the reaction), as the notes' special-area table says; the
//! read-protected range is a bad address (observed). **Vendor OTP is
//! programmable** through the controller, against the notes' "user write: no"
//! (a G-family statement never tested on the ST31H320). The only evidence
//! either way is ST's system-flash routine at `0x0080_391B` (op 0, reached from
//! the service slot `0x0080_6EEC`): when the vendor-OTP state byte at
//! `0x0080_7FBC` reads `0x96` or `0xFF` it calls the ROM's program-byte writer
//! on `0x0080_7FBD`. That shows the vendor
//! code *attempts* the write in some life-cycle states, not that silicon
//! accepts it. The path exists only with the vendor system-area image (the
//! stand-in refuses the call), and the firmware observed calling it does so
//! only on a recovery path and ignores the result.
//!
//! The first two user pages support one-way programming. Erasing any unit
//! that covers them raises the NVM protection event and leaves it intact.
//! The sector mapping of `NVM_PROTECT` remains unknown for this part.
//! Encryption, EDC and wear are unmodelled.
//!
//! # Loader door
//!
//! A debug write to an array is a direct poke, as rsemu's `st.flash` does.

mod timing;

use ::core::fmt;
use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;

use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use rsemu_core::error::{BusError, Error, Result};
use rsemu_core::machine::Instance;
use rsemu_core::machine::validate::{ClassSchema, PropSchema};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::sched::LazyHandle;
use rsemu_core::space::{
    AccessConstraints, Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region, RegionRef,
    RomStore, RomWrite,
};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::value::{Endian, Width};
use rsemu_core::wire::{WireId, WireSource};

use super::common::{self, Common, OperationClock};
use timing::Timing;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.nvm";
const STATE_VERSION: u32 = 2;

/// Approximate upper limit for single-cycle ST31 flash reads.
pub(super) const ZERO_WAIT_HZ: u64 = 15_000_000;

/// The controller window.
pub const REGISTER_BYTES: u64 = 0x1c;
/// User flash size on the ST31H320.
pub const FLASH_BYTES: u64 = 320 * 1024;
/// The vendor area and system flash.
pub const SYS_BYTES: u64 = 0x7000;
/// The read-protected hole.
pub const PROTECTED_BYTES: u64 = 0xf80;
/// Vendor OTP.
pub const OTP_BYTES: u64 = 0x80;
/// First two pages of the user array. Separate from the vendor OTP.
pub(super) const USER_OTP_BYTES: u32 = 128;
/// A page.
pub const PAGE: u64 = 64;
const BLOCK: u64 = 4 * PAGE;

pub(super) const FCTL_PROGRAM: u32 = 1 << 0;
const FCTL_ERASE: u32 = 1 << 1;
pub(super) const FCTL_CHAIN: u32 = 1 << 3;
const FCTL_BLOCK: u32 = 1 << 4;
const FSTAT_READY: u32 = 1 << 6;
const FSTAT_W0C: u32 = 0x3a8;
const FSOP_ACK: u32 = 1 << 0;
const FSOP_START: u32 = 1 << 5;
const FAUX_SECTOR: u32 = 1 << 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    fctl: u32,
    fstat: u32,
    fcfg: u32,
    protect: u32,
    fsop: u32,
    fsaddr: u32,
    faux: u32,
}

impl Default for State {
    fn default() -> State {
        State {
            fctl: 0,
            fstat: 0x41,
            fcfg: 0x22,
            protect: 0,
            fsop: 0x480,
            fsaddr: 0,
            faux: 0,
        }
    }
}

enum Operation {
    Erase { base: u64, len: u64 },
    Program { page: bool },
}

struct Shared {
    common: Arc<Common>,
    state: Mutex<State>,
    flash: Arc<RamStore>,
    sys: Arc<RomStore>,
    clock: OperationClock,
    timing: Timing,
    wait: Arc<AtomicBool>,
    otp: Mutex<Vec<u8>>,
    /// The NVM-protect event output.
    nvm_err: Mutex<Option<rsemu_core::wire::WireSource>>,
}

impl Shared {
    /// The read wait charges only the reader, independently of FSTAT.
    fn wait_for_read(&self, attrs: MemAttrs) {
        if !attrs.debug
            && self.wait.load(Ordering::Relaxed)
            && let Some(handle) = self.clock.lazy.link.handle()
        {
            let now = handle.reader_tick(attrs.requester.0);
            handle.stall_requester(attrs.requester.0, now.saturating_add(1));
        }
    }

    /// A program/erase of a protected area: `NVM_PROTECT_ERR` and the
    /// reaction, through `st31.sec`. Never with a lock held.
    fn protect_error(&self) {
        let src = self.nvm_err.lock().clone();
        if let Some(src) = src {
            src.pulse(rsemu_core::wire::Level::High);
        }
    }
}

/// The vendor area and system flash, read-only to user code.
#[derive(Debug)]
struct System(Arc<Shared>);

impl MemOps for System {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.0.sys.read_at(offset, dst)?;
        self.0.wait_for_read(attrs);
        Ok(())
    }

    fn steady_read(&self, _: u64, _: u64) -> bool {
        true
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.0.protect_error();
        Ok(())
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Shared {
    fn reset(&self) {
        let mut st = self.state.lock();
        *st = State::default();
        self.clock.cancel();
    }

    /// Account for accepted stores in order, even if the previous
    /// operation has yet to finish. A writer on a shared crystal may be
    /// ahead of the domain. Its position is a lower bound on the start.
    fn queue(&self, attrs: MemAttrs, cycles: u64) {
        if !self.clock.clocked() || cycles == 0 {
            return;
        }
        let writer = self.clock.lazy.sync(attrs);
        {
            let _guard = self.state.lock();
            let now = self.clock.lazy.tick();
            let start = self
                .clock
                .lazy
                .next()
                .unwrap_or(now)
                .max(writer.unwrap_or(now));
            self.clock.schedule((start - now).saturating_add(cycles));
        }
        self.clock.lazy.settle();
    }

    /// A store is a command only while a program or erase mode is set.
    fn mode(&self, offset: u64) -> Option<Operation> {
        let st = self.state.lock();
        if st.fctl & FCTL_ERASE != 0 {
            let len = if st.faux & FAUX_SECTOR != 0 {
                0x8000
            } else if st.fctl & FCTL_BLOCK != 0 {
                BLOCK
            } else {
                PAGE
            };
            Some(Operation::Erase {
                base: offset & !(len - 1),
                len,
            })
        } else if st.fctl & FCTL_PROGRAM != 0 {
            Some(Operation::Program {
                page: st.fctl & FCTL_CHAIN != 0,
            })
        } else {
            None
        }
    }

    fn read_reg(&self, offset: u64, reader: Option<u64>) -> Option<u32> {
        let st = self.state.lock();
        Some(match offset {
            0x00 => st.fctl,
            0x04 => {
                let at = reader.unwrap_or_else(|| self.clock.lazy.tick());
                if self.clock.lazy.next().is_some_and(|end| at < end) {
                    st.fstat & !FSTAT_READY
                } else {
                    st.fstat | FSTAT_READY
                }
            }
            0x08 => st.fcfg,
            0x0c => st.protect,
            0x10 => st.fsop,
            0x14 => 0,
            0x18 => st.fsaddr,
            _ => return None,
        })
    }

    fn write_reg(&self, offset: u64, value: u32) -> bool {
        let mut st = self.state.lock();
        match offset {
            0x00 => st.fctl = value & 0xff,
            0x04 => st.fstat &= value | !FSTAT_W0C,
            0x08 => st.fcfg = value & 0xff,
            0x0c => st.protect |= value & 0xffff,
            0x10 => {
                let rising = value & !st.fsop;
                if rising & FSOP_START != 0 {
                    st.fstat = (st.fstat | (1 << 5)) & !(1 << 8);
                }
                if rising & FSOP_ACK != 0 {
                    st.fstat &= !((1 << 5) | (1 << 9));
                }
                st.fsop = value & 0x7ff;
            }
            0x14 => {}
            0x18 => st.fsaddr = value,
            _ => return false,
        }
        true
    }
}

/// The controller registers.
struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        let sync = offset == 4 && !attrs.debug && self.0.clock.clocked();
        let reader = if sync {
            self.0.clock.lazy.sync(attrs)
        } else {
            None
        };
        let result = match self.0.read_reg(offset, reader) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.0.common.refuse(Some(dst), attrs),
        };
        if sync {
            self.0.clock.lazy.settle();
        }
        result
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if self.0.write_reg(offset, common::word(src)) {
            Ok(())
        } else {
            self.0.common.refuse(None, attrs)
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// `FAUX` at `0x4000_1400`.
struct Faux(Arc<Shared>);

impl fmt::Debug for Faux {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Faux").finish_non_exhaustive()
    }
}

impl MemOps for Faux {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        common::put(dst, self.0.state.lock().faux);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.0.state.lock().faux = common::word(src) & 0xff;
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// User flash. Every store goes through the controller.
struct Program(Arc<Shared>);

impl fmt::Debug for Program {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Program").finish_non_exhaustive()
    }
}

impl MemOps for Program {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.0.flash.read_at(offset, dst)?;
        self.0.wait_for_read(attrs);
        Ok(())
    }

    fn steady_read(&self, _: u64, _: u64) -> bool {
        true
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return self.0.flash.write_at(offset, src);
        }
        match self.0.mode(offset) {
            Some(Operation::Erase { base, .. }) if base < u64::from(USER_OTP_BYTES) => {
                self.0.protect_error();
                Ok(())
            }
            Some(Operation::Erase { base, len }) => {
                self.0.flash.fill(base, len.min(FLASH_BYTES - base), 0xff)?;
                self.0.queue(attrs, self.0.timing.erase(len));
                Ok(())
            }
            Some(Operation::Program { page }) => {
                let mut cur = alloc::vec![0u8; src.len()];
                self.0.flash.read_at(offset, &mut cur)?;
                for (c, s) in cur.iter_mut().zip(src) {
                    *c &= *s;
                }
                self.0.flash.write_at(offset, &cur)?;
                self.0
                    .queue(attrs, self.0.timing.program(page, offset, src.len()));
                Ok(())
            }
            None => self.0.common.refuse(None, attrs),
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// Vendor OTP: readable, programmed through the controller.
struct Otp(Arc<Shared>);

impl fmt::Debug for Otp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Otp").finish_non_exhaustive()
    }
}

impl MemOps for Otp {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let otp = self.0.otp.lock();
        let at = offset as usize;
        dst.copy_from_slice(&otp[at..at + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let mode = self.0.mode(offset);
        let mut otp = self.0.otp.lock();
        let at = offset as usize;
        match (attrs.debug, mode) {
            (true, _) => otp[at..at + src.len()].copy_from_slice(src),
            // One-time: programming clears bits, nothing erases.
            (false, Some(Operation::Program { page })) => {
                for (c, s) in otp[at..at + src.len()].iter_mut().zip(src) {
                    *c &= *s;
                }
                drop(otp);
                self.0
                    .queue(attrs, self.0.timing.program(page, offset, src.len()));
            }
            _ => {
                drop(otp);
                return self.0.common.refuse(None, attrs);
            }
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The read-protected hole.
struct Protected(Arc<Common>);

impl fmt::Debug for Protected {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Protected").finish_non_exhaustive()
    }
}

impl MemOps for Protected {
    fn read(&self, _offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.0.refuse(Some(dst), attrs)
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        self.0.refuse(None, attrs)
    }
}

/// The ST31 NVM: user flash, the vendor areas and the flash controller.
#[derive(Debug)]
pub struct Nvm {
    generator: Option<alloc::string::String>,
    shared: Arc<Shared>,
    regs: RegionRef,
    faux: RegionRef,
    flash: RegionRef,
    sys: RegionRef,
    protected: RegionRef,
    otp: RegionRef,
}

impl Nvm {
    /// Validate `props` and build the NVM.
    ///
    /// # Errors
    ///
    /// An image of the wrong size, a zero frequency or an unknown property.
    pub fn new(props: &Props) -> Result<Nvm> {
        let mut r = props.reader();
        let flash = r
            .optional_media("image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        let sys = r
            .optional_media("sys-image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        let otp = r
            .optional_media("otp-image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        let seed: u64 = r.or("seed", 1u64)?;
        let generator = r
            .optional_link("clk-gen")?
            .map(|l| alloc::string::String::from(l.as_str()));
        let cpu_hz = r.or_range("cpu-hz", ZERO_WAIT_HZ, 1..=u64::MAX)?;
        let timing = Timing::new(&mut r)?;
        r.finish()?;
        let sys = match sys {
            Some(image) => image.to_vec(),
            None => super::sysarea::build(seed),
        };
        let mut nvm = Nvm::build_arrays(
            flash.as_deref(),
            &sys,
            otp.as_deref(),
            generator.is_some() || cpu_hz > ZERO_WAIT_HZ,
            timing,
        )?;
        nvm.generator = generator;
        Ok(nvm)
    }

    /// Build one from its images. Missing user flash or OTP is erased.
    ///
    /// # Errors
    ///
    /// An image larger than its array, or a system image that is not 28 KiB.
    pub fn build(flash: Option<&[u8]>, sys: &[u8], otp: Option<&[u8]>) -> Result<Nvm> {
        Self::build_arrays(
            flash,
            sys,
            otp,
            false,
            Timing::new(&mut Props::new().reader())?,
        )
    }

    fn build_arrays(
        flash: Option<&[u8]>,
        sys: &[u8],
        otp: Option<&[u8]>,
        wait: bool,
        timing: Timing,
    ) -> Result<Nvm> {
        if sys.len() as u64 != SYS_BYTES {
            return Err(Error::Property(alloc::format!(
                "the ST31 system image is {SYS_BYTES} bytes (0x0080_0000-0x0080_6FFF), not {}",
                sys.len()
            )));
        }
        let store = Arc::new(RamStore::try_new(FLASH_BYTES)?);
        store
            .fill(0, FLASH_BYTES, 0xff)
            .map_err(|_| Error::Property("flash".into()))?;
        if let Some(image) = flash {
            if image.len() as u64 > FLASH_BYTES {
                return Err(Error::Property(alloc::format!(
                    "the user flash image is {} bytes, more than the {FLASH_BYTES} the part has",
                    image.len()
                )));
            }
            store
                .write_at(0, image)
                .map_err(|_| Error::Property("flash".into()))?;
        }
        let mut otp_bytes = alloc::vec![0xffu8; OTP_BYTES as usize];
        if let Some(image) = otp {
            if image.len() as u64 > OTP_BYTES {
                return Err(Error::Property(
                    "the vendor OTP image is more than 128 bytes".into(),
                ));
            }
            otp_bytes[..image.len()].copy_from_slice(image);
        }
        let shared = Arc::new(Shared {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            flash: Arc::clone(&store),
            sys: Arc::new(RomStore::from_slice(sys)),
            clock: OperationClock::default(),
            timing,
            wait: Arc::new(AtomicBool::new(wait)),
            otp: Mutex::with_rank(LockRank::DEVICE, otp_bytes),
            nvm_err: Mutex::with_rank(LockRank::WIRE, None),
        });
        let regs = Arc::new(Region::io(
            "nvm.regs",
            REGISTER_BYTES,
            Arc::new(Regs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let faux = Arc::new(Region::io(
            "nvm.faux",
            4,
            Arc::new(Faux(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        // A direct span bypasses MemOps. Keep it for single-cycle arrays
        // and route timed reads through the device, retaining the same
        // widths and alignment on the read side in either case.
        let user: Arc<dyn MemOps> = Arc::new(Program(Arc::clone(&shared)));
        let read_side = if wait {
            Region::io("nvm.flash.array", FLASH_BYTES, Arc::clone(&user))
                .with_constraints(AccessConstraints::ANY)
        } else {
            Region::ram("nvm.flash.array", store)
        };
        let write_side = Region::io("nvm.flash.program", FLASH_BYTES, user);
        let flash: RegionRef = Arc::new(Region::container(
            "nvm.flash",
            FLASH_BYTES,
            alloc::vec![
                Mapping::new(read_side, 0).with_perms(Perms::RX),
                Mapping::new(write_side, 0).with_perms(Perms::WRITE),
            ],
        ));
        let system: Arc<dyn MemOps> = Arc::new(System(Arc::clone(&shared)));
        let sys_read = if wait {
            Region::io("nvm.sys.array", SYS_BYTES, Arc::clone(&system))
                .with_constraints(AccessConstraints::ANY)
        } else {
            Region::rom("nvm.sys.array", Arc::clone(&shared.sys), RomWrite::Ignore)
        };
        let sys_write = Region::io("nvm.sys.protect", SYS_BYTES, system);
        let sys: RegionRef = Arc::new(Region::container(
            "nvm.sys",
            SYS_BYTES,
            alloc::vec![
                Mapping::new(sys_read, 0).with_perms(Perms::RX),
                Mapping::new(sys_write, 0).with_perms(Perms::WRITE),
            ],
        ));
        let protected = Arc::new(Region::io(
            "nvm.protected",
            PROTECTED_BYTES,
            Arc::new(Protected(Arc::clone(&shared.common))) as Arc<dyn MemOps>,
        ));
        let otp = Arc::new(Region::io(
            "nvm.otp",
            OTP_BYTES,
            Arc::new(Otp(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        Ok(Nvm {
            generator: None,
            shared,
            regs,
            faux,
            flash,
            sys,
            protected,
            otp,
        })
    }

    /// The user flash, as it stands.
    #[must_use]
    pub fn flash_bytes(&self) -> Vec<u8> {
        let mut v = alloc::vec![0u8; FLASH_BYTES as usize];
        let _ = self.shared.flash.read_at(0, &mut v);
        v
    }

    /// Overwrite user flash at `offset` (a loader's or a test's door).
    ///
    /// # Errors
    ///
    /// Past the end of flash.
    pub fn poke_flash(&self, offset: u64, bytes: &[u8]) -> MemResult {
        self.shared.flash.write_at(offset, bytes)
    }
}

impl Device for Nvm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        self.shared.clock.clocked() || self.shared.wait.load(Ordering::Relaxed)
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.clock.lazy.attach(handle);
    }

    fn current_tick(&self) -> u64 {
        self.shared.clock.lazy.tick()
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.clock.lazy.next()
    }

    fn advance_to(&self, tick: u64) {
        let _guard = self.shared.state.lock();
        self.shared.clock.advance(tick);
    }

    fn quiet_between_events(&self) -> bool {
        true
    }

    fn reset(&self, _kind: ResetKind) {
        // The arrays are non-volatile; the controller, NVM_PROTECT included
        // (POR/RST 0x0000 in the register map), goes back to its reset state.
        self.shared.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.shared.state.lock();
        for v in [
            st.fctl, st.fstat, st.fcfg, st.protect, st.fsop, st.fsaddr, st.faux,
        ] {
            w.write_u32(v)?;
        }
        w.write_bytes(&self.flash_bytes())?;
        w.write_bytes(&self.shared.otp.lock())?;
        self.shared.clock.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let st = State {
            fctl: r.read_u32()?,
            fstat: r.read_u32()?,
            fcfg: r.read_u32()?,
            protect: r.read_u32()?,
            fsop: r.read_u32()?,
            fsaddr: r.read_u32()?,
            faux: r.read_u32()?,
        };
        let flash = r.read_bytes()?;
        let otp = r.read_bytes()?;
        if flash.len() as u64 != FLASH_BYTES || otp.len() as u64 != OTP_BYTES {
            return Err(Error::State(
                "snapshot has an ST31 NVM of the wrong size".into(),
            ));
        }
        self.shared.clock.load(r)?;
        self.shared
            .flash
            .write_at(0, flash)
            .map_err(|_| Error::State("flash".into()))?;
        self.shared.otp.lock().copy_from_slice(otp);
        *self.shared.state.lock() = st;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        Some(Arc::clone(match name {
            "" | "regs" => &self.regs,
            "faux" => &self.faux,
            "flash" => &self.flash,
            "sys" => &self.sys,
            "protected" => &self.protected,
            "otp" => &self.otp,
            _ => return None,
        }))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "nvm-err" {
            *self.shared.nvm_err.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.shared.common.connect(port, &source), port, CLASS_NAME)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let weak = Arc::downgrade(&self.shared);
        Common::sink(
            &self.shared.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(shared) = weak.upgrade() {
                    shared.clock.lazy.sync_marked();
                    shared.reset();
                    shared.clock.lazy.settle();
                }
            })),
        )
    }
}

impl Instance for Nvm {
    fn bind(&self, ctx: &rsemu_core::machine::BindCtx<'_>) -> Result<()> {
        let tree = if let Some(name) = &self.generator {
            let tree = ctx
                .export_as::<super::clocks::Tree>(name, rsemu_core::device::ExportId::CLOCK_TREE)?;
            tree.attach_flash(self.shared.wait.clone());
            Some(tree)
        } else {
            None
        };
        if let Some(domain) = ctx.domain() {
            let rate = ctx
                .clocks()
                .domain_frequency(domain)
                .map_err(|e| Error::Property(alloc::format!("NVM clock: {e}")))?;
            self.shared.timing.set_rate(rate, tree);
            self.shared.clock.set_clocked(true);
        }
        Ok(())
    }
}

/// The `st31.nvm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 user flash, vendor area, vendor OTP and the flash controller the ROM drives",
    properties: &[
        PropertySpec {
            name: "clk-gen",
            kind: ValueKind::Link,
            required: false,
            summary: "ST31 clock generator for live CPU frequency changes",
        },
        PropertySpec {
            name: "cpu-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "CPU frequency in Hz, one extra flash read cycle above 15 MHz (use the CPU clock, no wait if omitted)",
        },
        PropertySpec {
            name: "byte-program-us",
            kind: ValueKind::Uint,
            required: false,
            summary: "program time per byte in microseconds (default 10)",
        },
        PropertySpec {
            name: "page-program-us",
            kind: ValueKind::Uint,
            required: false,
            summary: "program time for a full chained page in microseconds (default 530)",
        },
        PropertySpec {
            name: "page-erase-us",
            kind: ValueKind::Uint,
            required: false,
            summary: "erase time for one page in microseconds (default 1650)",
        },
        PropertySpec {
            name: "block-erase-us",
            kind: ValueKind::Uint,
            required: false,
            summary: "erase time for four pages in microseconds (default 2800)",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "the user flash, 0x0010_0000-0x0014_FFFF (erased if absent)",
        },
        PropertySpec {
            name: "sys-image",
            kind: ValueKind::Media,
            required: false,
            summary: "the vendor area and system flash, 0x0080_0000-0x0080_6FFF (a stand-in without it)",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "what the stand-in system area's serial number is drawn from (default 1)",
        },
        PropertySpec {
            name: "otp-image",
            kind: ValueKind::Media,
            required: false,
            summary: "vendor OTP, 0x0080_7F80-0x0080_7FFF (erased if absent)",
        },
    ],
    construct: |props| Ok(Box::new(Nvm::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Nvm::new(props)?)))
}

/// What the validator should know about `st31.nvm`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("clk-gen", ValueKind::Link))
            .prop(PropSchema::new("cpu-hz", ValueKind::Uint).range(1, u64::MAX))
            .prop(PropSchema::new("byte-program-us", ValueKind::Uint).range(0, u64::from(u32::MAX)))
            .prop(PropSchema::new("page-program-us", ValueKind::Uint).range(0, u64::from(u32::MAX)))
            .prop(PropSchema::new("page-erase-us", ValueKind::Uint).range(0, u64::from(u32::MAX)))
            .prop(PropSchema::new("block-erase-us", ValueKind::Uint).range(0, u64::from(u32::MAX)))
            .prop(PropSchema::new("image", ValueKind::Media))
            .prop(PropSchema::new("sys-image", ValueKind::Media))
            .prop(PropSchema::new("seed", ValueKind::Uint))
            .prop(PropSchema::new("otp-image", ValueKind::Media))
            .region("")
            .region("regs")
            .region("faux")
            .region("flash")
            .region("sys")
            .region("protected")
            .region("otp")
            .port("nvm-err", rsemu_core::machine::validate::PortDir::Out),
        false,
    )
}

#[cfg(test)]
mod tests {
    mod timing;
    use super::*;
    use rsemu_core::clock::{ClockForest, Rational};
    use rsemu_core::props::Value;
    use rsemu_core::sched::{Budget, Consumed, LazyDevice, Runnable, Scheduler, TickCursor};
    use rsemu_core::space::{AccessPurpose, AddressSpace, RequesterId};

    fn nvm() -> Nvm {
        Nvm::build(None, &[0u8; SYS_BYTES as usize], None).unwrap()
    }

    fn reg(n: &Nvm, off: u64, v: u32) {
        Regs(Arc::clone(&n.shared))
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn store(n: &Nvm, off: u64, bytes: &[u8]) {
        Program(Arc::clone(&n.shared))
            .write(off, bytes, MemAttrs::DEFAULT)
            .unwrap();
    }

    struct Memory(Arc<Nvm>);

    impl LazyDevice for Memory {
        fn current_tick(&self) -> u64 {
            self.0.current_tick()
        }

        fn advance_to(&mut self, tick: u64) {
            self.0.advance_to(tick);
        }
    }

    /// A bus master with a real scheduler cursor. Outside a run even a
    /// timed array has nobody to charge, just like a debugger's access.
    struct Probe {
        space: AddressSpace,
        cursor: Arc<Mutex<Option<TickCursor>>>,
        wait: bool,
    }

    impl Runnable for Probe {
        fn run(&mut self, budget: Budget) -> Consumed {
            let cursor = self.cursor.lock().clone().unwrap();
            let master = MemAttrs::DEFAULT.with_requester(RequesterId(1));
            let mut tick = cursor.anchor();
            for addr in [0x0010_0000, 0x0080_0000] {
                for (purpose, width) in [
                    (AccessPurpose::DATA, Width::U32),
                    (AccessPurpose::FETCH, Width::U16),
                ] {
                    let attrs = master.with_purpose(purpose);
                    tick += 1; // the master pays the base cycle
                    cursor.set(tick);
                    let debug = self
                        .space
                        .read(addr, width, attrs.with_debug(true))
                        .unwrap();
                    assert_eq!(cursor.take_stall(), 0);
                    assert_eq!(self.space.read(addr, width, attrs), Ok(debug));
                    let until = cursor.take_stall();
                    assert_eq!(until, if self.wait { tick + 1 } else { 0 });
                    tick = tick.max(until);
                }
            }
            // Stores retain the controller protocol and never owe the
            // extra read cycle, including the programming read-modify-write.
            self.space
                .write(0x4000_2400, Width::U32, 1, master)
                .unwrap();
            self.space
                .write(0x0010_0000, Width::U8, 0x3f, master)
                .unwrap();
            self.space
                .write(0x0010_0000, Width::U8, 0xf0, master)
                .unwrap();
            assert_eq!(cursor.take_stall(), 0);
            Consumed::new(budget.ticks)
        }
    }

    #[test]
    fn flash_read_waits_start_above_15_mhz() {
        let with_hz = |hz| Nvm::new(&Props::new().with("cpu-hz", Value::Uint(hz)));
        assert!(with_hz(0).is_err());
        for (hz, wait) in [
            (None, false),
            (Some(15_000_000), false),
            (Some(15_000_001), true),
            (Some(27_500_000), true),
        ] {
            let n = Arc::new(hz.map_or_else(|| Nvm::new(&Props::new()), with_hz).unwrap());
            assert_eq!(n.is_lazy(), wait);
            let space = AddressSpace::new("mem", 32);
            for (name, addr) in [
                ("flash", 0x0010_0000),
                ("sys", 0x0080_0000),
                ("regs", 0x4000_2400),
            ] {
                space.topology().map(n.region(name).unwrap(), addr).unwrap();
            }
            for addr in [0x0010_0000, 0x0080_0000] {
                assert!(space.steady_read(addr, Width::U32));
                assert!(space.steady_fetch(addr, Width::U16));
                assert_eq!(space.direct_span(addr, 4, Perms::RX).is_some(), !wait);
            }
            let mut forest = ClockForest::new();
            let rate = Rational::new(hz.unwrap_or(27_500_000), 1).unwrap();
            let cpu = forest.add_oscillator("cpu", rate).unwrap();
            let mut sched = Scheduler::new(forest, Default::default());
            let cursor = Arc::new(Mutex::new(None));
            let probe = Probe {
                space,
                cursor: Arc::clone(&cursor),
                wait,
            };
            let id = sched.add_runnable(cpu, Box::new(probe));
            sched.bind_requester(id, 1).unwrap();
            *cursor.lock() = Some(sched.runnable_cursor(id).unwrap());
            if n.is_lazy() {
                let lazy = sched.add_lazy_device(cpu, Box::new(Memory(Arc::clone(&n))));
                n.attach_lazy(sched.lazy_handle(lazy).unwrap());
            }
            sched.run_quantum().unwrap();
            assert_eq!(n.flash_bytes()[0], 0x30);
            // Timing is configuration. A timed and untimed array use
            // exactly the same snapshot layout.
            common::assert_round_trip(&*n, &nvm());
        }
    }

    /// The ROM's page program, then page and block erase, in the order the
    /// readable ROM's flash services drive the controller.
    #[test]
    fn a_snapshot_round_trips() {
        let n = nvm();
        reg(&n, 0x00, FCTL_PROGRAM);
        store(&n, 0x140, &0x1234_5678u32.to_le_bytes());
        reg(&n, 0x00, 0);
        reg(&n, 0x08, 0x23);
        crate::st31::common::assert_round_trip(&n, &nvm());
    }

    #[test]
    fn program_and_erase_as_the_rom_does() {
        let n = nvm();
        reg(&n, 0x00, FCTL_PROGRAM);
        reg(&n, 0x00, FCTL_PROGRAM | 8);
        store(&n, 0x140, &0x1234_5678u32.to_le_bytes());
        store(&n, 0x144, &[0x0f]);
        reg(&n, 0x00, FCTL_PROGRAM);
        reg(&n, 0x00, 0);
        let f = n.flash_bytes();
        assert_eq!(&f[0x140..0x146], &[0x78, 0x56, 0x34, 0x12, 0x0f, 0xff]);
        // Programming only clears bits.
        reg(&n, 0x00, FCTL_PROGRAM);
        store(&n, 0x140, &[0xff, 0x00]);
        reg(&n, 0x00, 0);
        assert_eq!(&n.flash_bytes()[0x140..0x142], &[0x78, 0x00]);
        // Page erase from an unaligned address.
        reg(&n, 0x00, FCTL_ERASE);
        store(&n, 0x145, &[0]);
        reg(&n, 0x00, 0);
        assert!(n.flash_bytes()[0x140..0x180].iter().all(|&b| b == 0xff));
        // Block erase.
        n.poke_flash(0x200, &[0; 0x100]).unwrap();
        reg(&n, 0x00, FCTL_ERASE | FCTL_BLOCK);
        store(&n, 0x2c0, &[0]);
        reg(&n, 0x00, 0);
        assert!(n.flash_bytes()[0x200..0x300].iter().all(|&b| b == 0xff));
    }

    #[test]
    fn unclocked_fstat_is_ready_and_its_errors_clear_on_zero() {
        let n = nvm();
        let regs = Regs(Arc::clone(&n.shared));
        let mut b = [0u8; 4];
        regs.read(0x04, &mut b, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(b), 0x41);
        n.shared.state.lock().fstat |= 0x288;
        reg(&n, 0x04, !0x288);
        regs.read(0x04, &mut b, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(b) & 0x288, 0);
    }
}
