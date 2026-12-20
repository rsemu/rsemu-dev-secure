//! The ST31's core, `st31.core`: rsemu's SC000 with the vendor code that is
//! not in the machine handled in Rust.
//!
//! Two places in the ST31 map hold vendor code a board may not have an image
//! of, and that the firmware enters anyway:
//!
//! * **the hidden boot ROM**, which the ROM vector table sends every reset to
//!   (`0x0004_2081`) and which nobody can read;
//! * **the system-area service table** at `0x0080_6E90`, 25 four-byte entry
//!   points through which firmware erases and programs its flash
//!   (`docs/platforms/st31h320.md`, "Vendor services") — when the board
//!   has no image of the system area ([`sysarea`]).
//!
//! Except for the idle hook, the entries hold `b .; nop`.
//! The wrapped `cpu.arm.v7m` core calls
//! back after executing the branch at one of these addresses, charging
//! its fetch and branch cycles. The service runs here in Rust against the
//! core's registers and the machine's bus. Execution continues in the same
//! budget at the caller (`lr`) with the result in `r0`, or at user code for
//! the reset entry. A busy program or erase service first polls the
//! controller in the stand-in system area. A registered delay callback
//! runs through a guest BLX, preserving the wait across interrupts.
//!
//! Slot 18 sleeps in WFE. Other unmatched waits without a callback stay until a later
//! budget. Interrupts can still preempt the wait. Other instructions at
//! the entry points execute normally, including a board's own service table.
//!
//! # The services
//!
//! **Reset** (`0x0004_2080`): zero `0x2000_0000`–`0x2000_027F` and install
//! the values the vendor loader leaves for the ROM flash driver (`[0x70] =
//! 0xB5`, `[0x60..0x68] = -1`, `[0x1C4] = 0x0010_0000`, `[0x1C8] =
//! 0x0010_007F`; harmless without the vendor ROM, needed with it), then
//! enter the user code at `0x0010_0100` with the stack pointer the vector
//! table gave. The NMI entry (`0x0004_2084`) is left spinning: firmware that
//! takes NMIs installs its own vector table first.
//!
//! **System-area slots** (vendor convention: arguments in `r0`–`r2`, status
//! in `r0`, 0 for success; `0x80` outside writable user flash, as the
//! vendor's range-checked wrappers answer):
//!
//! | Entry | Service |
//! | --- | --- |
//! | `0x0080_6E9C` | erase the 64-byte page holding `r0` |
//! | `0x0080_6EA0` | erase the 256-byte block holding `r0` |
//! | `0x0080_6EA4` | erase the 32 KiB sector holding `r0` |
//! | `0x0080_6EA8` | program `r1` bytes at `r2` from `r0` (zeros if `r0` = 0) |
//! | `0x0080_6EAC` | program the 64-byte page holding `r1` from `r0` |
//! | `0x0080_6EB0` | program the word `r0` at `r1` |
//! | `0x0080_6EB4` | program the byte `r0` at `r1` |
//! | `0x0080_6ED0` | register the delay callback in `r0`, or clear it with 0 |
//! | `0x0080_6EDC` | busy wait for any bit in the `r0` status mask |
//!
//! The driver also handles configuration, status, scan, profile, wait
//! and system information calls. Unsupported operations return refusal (0x80).
//!
//! Erasing and programming go through the modelled flash controller exactly
//! as the ROM drives it — the mode bit in `FCTL` (`0x4000_2400`), an ordinary
//! store, the mode bit cleared — so `st31.nvm` applies its own rules.

mod services;

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;

use super::sysarea;
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use rsemu_core::error::Result;
use rsemu_core::machine::validate::{ClassSchema, PropSchema};
use rsemu_core::machine::{BindCtx, Instance};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::sched::{Budget, Consumed, TickCursor};
use rsemu_core::space::MemAttrs;
use rsemu_core::state::{ChunkReader, ChunkWriter, Source as _};
use rsemu_core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use rsemu_core::value::Width;
use rsemu_core::wire::{WireId, WireSource};
use rsemu_cpu_arm::v7m::ArmV7m;
use services::Driver;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.core";

/// The instruction a stand-in entry point holds: `b .`.
pub const SPIN: u16 = 0xe7fe;

/// The hidden reset entry (the vector's target, less the Thumb bit).
pub const RESET_ENTRY: u32 = 0x0004_2080;
/// The user code entry point.
pub const USER_ENTRY: u32 = 0x0010_0100;
/// The first system-area service slot.
pub const SLOTS: u32 = 0x0080_6e90;
/// How many service slots there are.
pub const SLOT_COUNT: u32 = 25;

const SYS: u32 = 0x0080_0000;
const LOAD_CALLBACK: u32 = SYS + sysarea::LOAD_CALLBACK_AT as u32;
const FLASH_EVENT: u32 = SYS + sysarea::FLASH_EVENT_AT as u32;
const FCTL: u64 = 0x4000_2400;
const FAUX: u64 = 0x4000_1400;
const FLASH_START: u32 = 0x0010_0000;
const FLASH_END: u32 = 0x0015_0000;

/// The ST31 core: rsemu's ARMv7-M core plus the stand-in services.
#[derive(Debug)]
pub struct Core {
    inner: Arc<ArmV7m>,
    driver: Mutex<Driver>,
    synthetic_table: bool,
    signature: Option<alloc::string::String>,
    generator: Option<alloc::string::String>,
    security: Option<alloc::string::String>,
    alarms: Mutex<Option<Arc<AtomicU64>>>,
}

impl Core {
    /// Build from ARM properties and the optional system area medium.
    /// A supplied table always executes as guest code, even if a parking
    /// loop happens to match a stand-in instruction for instruction.
    ///
    /// # Errors
    ///
    /// Whatever the core refuses.
    pub fn new(props: &Props) -> Result<Core> {
        let mut arm = props.clone();
        arm.remove("sys-image");
        arm.remove("signature");
        arm.remove("clk-gen");
        arm.remove("alarm-source");
        let synthetic_table = props
            .reader()
            .optional_media("sys-image")?
            .is_none_or(|m| m.is_empty());
        Ok(Core {
            inner: Arc::new(ArmV7m::from_props(&arm)?),
            synthetic_table,
            generator: props
                .reader()
                .optional_link("clk-gen")?
                .map(|link| link.as_str().into()),
            security: props
                .reader()
                .optional_link("alarm-source")?
                .map(|link| link.as_str().into()),
            alarms: Mutex::with_rank(LockRank::DEVICE, None),
            signature: props
                .reader()
                .optional_link("signature")?
                .map(|link| link.as_str().into()),
            driver: Mutex::with_rank(LockRank::DEVICE, Driver::default()),
        })
    }

    /// The wrapped core.
    #[must_use]
    pub fn inner(&self) -> &Arc<ArmV7m> {
        &self.inner
    }

    fn read(&self, addr: u32, width: Width) -> Option<u32> {
        let space = self.inner.space()?;
        space
            .read(u64::from(addr), width, MemAttrs::DEFAULT)
            .ok()
            .map(|v| v as u32)
    }

    fn write(&self, addr: u64, width: Width, value: u32) {
        if let Some(space) = self.inner.space() {
            let _ = space.write(addr, width, u64::from(value), MemAttrs::DEFAULT);
        }
    }

    fn service_entry(pc: u32) -> bool {
        matches!(pc, RESET_ENTRY | LOAD_CALLBACK)
            || ((SLOTS..SLOTS + 4 * SLOT_COUNT).contains(&pc) && pc.is_multiple_of(4))
    }

    fn service(&self, pc: u32) {
        if pc != RESET_ENTRY && !self.synthetic_table {
            return;
        }
        // The core just executed B . Check the whole stand-in.
        // A debug read can see the hidden ROM and adds no flash wait.
        let here = self
            .inner
            .space()
            .and_then(|s| s.read(u64::from(pc), Width::U32, MemAttrs::DEBUG).ok());
        if here != Some(0x46c0_0000 | u64::from(SPIN)) {
            return;
        }
        if pc == RESET_ENTRY {
            self.reset_service();
            return;
        }
        if pc == LOAD_CALLBACK {
            // Sample slot 16 each iteration, including changes made by
            // a callback or ISR. The transfer itself is a guest BLX.
            let callback = if self.flash_status() == services::BUSY {
                self.delay_callback().unwrap_or(0)
            } else {
                0
            };
            self.inner.set_reg(3, callback);
            self.inner.set_pc(pc + 4);
            return;
        }
        let r = |n: u8| self.inner.reg(n);
        let slot = (pc - SLOTS) / 4;
        let Some(status) = self.os_service(slot, [r(0), r(1), r(2)]) else {
            if slot == 18 {
                self.inner.set_pc(FLASH_EVENT);
            } else if slot == 19
                && self.delay_callback().is_some()
                && self.flash_status() == services::BUSY
            {
                self.inner.set_pc(SYS + sysarea::MASK_DELAY_AT as u32);
            }
            return;
        };
        if (3..=9).contains(&slot) && status == services::BUSY {
            let wait = if self.delay_callback().is_some() {
                sysarea::FLASH_DELAY_AT
            } else {
                sysarea::FLASH_WAIT_AT
            };
            self.inner.set_pc(SYS + wait as u32);
            return;
        }
        self.inner.set_reg(0, status);
        self.inner.set_pc(self.inner.reg(14) & !1);
    }

    // A completion is a wake source only inside the synthetic wait. The
    // PC after WFE and r0 are already part of the CPU snapshot. Sample
    // FSTAT without advancing the controller from a scheduler query.
    fn flash_event_pending(&self) -> bool {
        self.synthetic_table
            && self.inner.is_asleep()
            && self.inner.pc() == FLASH_EVENT + 2
            && self
                .inner
                .space()
                .and_then(|space| space.read(FCTL + 4, Width::U32, MemAttrs::DEBUG).ok())
                .is_some_and(|status| status as u32 & self.inner.reg(0) != 0)
    }

    fn reset_service(&self) {
        *self.driver.lock() = Driver::default();
        for a in (0x2000_0000u64..0x2000_0280).step_by(4) {
            self.write(a, Width::U32, 0);
        }
        self.write(0x2000_0070, Width::U32, 0xb5);
        for a in [0x2000_0060u64, 0x2000_0064, 0x2000_0068] {
            self.write(a, Width::U32, u32::MAX);
        }
        self.write(0x2000_01c4, Width::U32, FLASH_START);
        self.write(
            0x2000_01c8,
            Width::U32,
            FLASH_START + super::nvm::USER_OTP_BYTES - 1,
        );
        self.inner.set_pc(USER_ENTRY);
    }

    fn writable_flash(start: u32, len: u32) -> bool {
        // The synthetic system area reserves the first two user pages.
        // Test the whole span, including the aligned base of an erase.
        start >= FLASH_START + super::nvm::USER_OTP_BYTES
            && u64::from(start) + u64::from(len) <= u64::from(FLASH_END)
    }

    fn erase(&self, addr: u32, unit: u32, mode: u32, sector: bool) -> u32 {
        let base = addr & !(unit - 1);
        if !Core::writable_flash(base, unit) {
            return 0x80;
        }
        if sector {
            self.write(FAUX, Width::U32, 0x80);
        }
        self.write(FCTL, Width::U32, mode);
        self.write(u64::from(base), Width::U8, 0);
        self.write(FCTL, Width::U32, 0);
        if sector {
            self.write(FAUX, Width::U32, 0);
        }
        self.flash_status()
    }

    fn program(&self, src: Source, len: u32, dst: u32) -> u32 {
        use super::nvm::{FCTL_CHAIN, FCTL_PROGRAM, PAGE};

        if !Core::writable_flash(dst, len) {
            return 0x80;
        }
        let bytes: Vec<u8> = match src {
            Source::Bytes(b) => b,
            Source::Memory(0) => alloc::vec![0; len as usize],
            Source::Memory(at) => {
                // SEC can signal a reset or NMI while completing the read
                // with zero on the bus. Never send those bytes to flash.
                let alarms = self.alarms.lock().clone();
                let count = || alarms.as_ref().map(|a| a.load(Ordering::Relaxed));
                let before = count();
                let mut data = Vec::with_capacity(len as usize);
                for i in 0..len {
                    let Some(byte) = self.read(at.wrapping_add(i), Width::U8) else {
                        return 0x80;
                    };
                    if count() != before {
                        return 0x80;
                    }
                    data.push(byte as u8);
                }
                data
            }
        };
        // Use chained page mode for whole pages. A leading or trailing
        // partial page is ordinary byte programming.
        let mut at = u64::from(dst);
        let mut rest = bytes.as_slice();
        while !rest.is_empty() {
            let room = PAGE - at % PAGE;
            let count = rest.len().min(room as usize);
            let mode = if count == PAGE as usize {
                FCTL_PROGRAM | FCTL_CHAIN
            } else {
                FCTL_PROGRAM
            };
            self.write(FCTL, Width::U32, mode);
            for &byte in &rest[..count] {
                self.write(at, Width::U8, u32::from(byte));
                at += 1;
            }
            rest = &rest[count..];
        }
        self.write(FCTL, Width::U32, 0);
        self.flash_status()
    }
}

enum Source {
    Memory(u32),
    Bytes(Vec<u8>),
}

impl Device for Core {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn set_spin_detector(
        &self,
        cpu: u32,
        detector: Option<Arc<rsemu_core::spin::Detector>>,
    ) -> bool {
        self.inner.set_spin_detector(cpu, detector)
    }

    fn exceptions(&self) -> Option<Vec<rsemu_core::trace::ExceptionCount>> {
        self.inner.exceptions()
    }

    fn attach_cursor(&self, cursor: TickCursor) {
        Device::attach_cursor(&*self.inner, cursor);
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.inner.realize(ctx)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        self.inner.connect(port, source)
    }

    fn announce(&self, port: &str) {
        self.inner.announce(port);
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        self.inner.sink(port, sources)
    }

    fn reset(&self, kind: ResetKind) {
        *self.driver.lock() = Driver::default();
        self.inner.reset(kind);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.driver.lock().save(w)?;
        self.inner.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let driver = Driver::load(r)?;
        self.inner.load(r)?;
        *self.driver.lock() = driver;
        Ok(())
    }

    fn is_runnable(&self) -> bool {
        self.inner.is_runnable()
    }

    fn run_parked(&self) -> Option<u64> {
        let ticks = self.inner.run_parked()?;
        (!self.flash_event_pending()).then_some(ticks)
    }

    fn run(&self, budget: Budget) -> Consumed {
        if self.flash_event_pending() {
            self.inner.signal_event();
        }
        Consumed::new(self.inner.run_budget_with_self_branch(
            budget.ticks,
            Self::service_entry,
            |pc| self.service(pc),
        ))
    }
}

impl Instance for Core {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        self.inner.bind(ctx)?;
        if let (Some(name), Some(domain)) = (&self.generator, ctx.domain()) {
            let tree = ctx
                .export_as::<super::clocks::Tree>(name, rsemu_core::device::ExportId::CLOCK_TREE)?;
            tree.bind_core(domain);
        }
        if let Some(name) = &self.security {
            *self.alarms.lock() = Some(ctx.export_as::<AtomicU64>(name, super::sec::ALARMS)?);
        }
        if let Some(name) = &self.signature {
            let observer =
                ctx.export_as::<super::regfile::Regs>(name, super::regfile::SIGNATURE)?;
            self.inner.set_observer(Some(observer));
        }
        Ok(())
    }
}

/// The `st31.core` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 2,
    summary: "ST31 SC000 core: cpu.arm.v7m with the stand-in vendor entry points serviced in Rust",
    properties: &[
        super::clocks::POWER_LINK,
        PropertySpec {
            name: "alarm-source",
            kind: ValueKind::Link,
            required: false,
            summary: "ST31 security controller reporting alarms to flash services",
        },
        PropertySpec {
            name: "signature",
            kind: ValueKind::Link,
            required: false,
            summary: "ST31 code and data signature unit observing this core",
        },
        PropertySpec {
            name: "sys-image",
            kind: ValueKind::Media,
            required: false,
            summary: "the same optional system area image as st31.nvm, disabling table stand-ins when supplied",
        },
    ],
    construct: |props| Ok(Box::new(Core::new(props)?)),
};

/// Prepend the reset driver state to an old ARM snapshot. Its optional
/// tail must remain last so the ARM loader can still detect it.
///
/// # Errors
///
/// Returns an error if this migration was already registered.
pub fn migrations(migrations: &mut rsemu_core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        Driver::default().save(out)?;
        out.extend_from_slice(r.take(r.remaining())?);
        Ok(())
    })
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Core::new(props)?)))
}

/// What the validator should know about `st31.core`: everything
/// `cpu.arm.v7m` takes.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut s = rsemu_cpu_arm::v7m::schema();
    s.class = alloc::string::String::from(CLASS_NAME);
    s.prop(PropSchema::new("clk-gen", ValueKind::Link))
        .prop(PropSchema::new("sys-image", ValueKind::Media))
        .prop(PropSchema::new("signature", ValueKind::Link))
        .prop(PropSchema::new("alarm-source", ValueKind::Link))
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::borrow::Cow;
    use rsemu_core::state::Migrations;

    #[test]
    fn migration_keeps_the_optional_arm_tail_after_the_reset_driver() {
        let mut table = Migrations::new();
        migrations(&mut table).unwrap();
        let old = [0xab, 0xcd, 0, 1, 42, 0, 0, 0];
        let bytes = table
            .upgrade(CLASS_NAME, 1, CLASS.version, Cow::Borrowed(&old))
            .unwrap();
        let mut expected = Vec::new();
        Driver::default().save(&mut expected).unwrap();
        expected.extend_from_slice(&old);
        assert_eq!(bytes.as_ref(), expected);
    }
}
