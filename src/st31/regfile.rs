//! The ST31 register blocks: `st31.clk`, `st31.sysinfo`,
//! `st31.stby` and `st31.cs`.
//!
//! All four share a table of register access rules. Each entry specifies
//! its reset value, writable bits, bits cleared by writing zero (`rc`),
//! bits that can only be set (`rs`) and retention across warm reset.
//!
//! # `st31.clk` — clock generator, sensors, power (`0x4000_5580`)
//!
//! `docs/platforms/st31h320.md`, "Clocks", "Power, reset and standby" and
//! "Security controller and watchdog". `0x4000_55A8` and above are bad addresses on the
//! ST31H320 (observed), so the window is `0x28` bytes.
//!
//! | Offset | Register | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `CLK_CTRL` | `0x1F` | `MUL`, `EXT_CLK_EN`, `JIT_LEVEL`, `PERF_LEVEL` |
//! | `0x04` | `NES_CLK_CTRL` | `0x111` | NESCRYPT source, jitter and performance |
//! | `0x08` | `SENS_CTRL` | `0x1F00` | reserved 12:8 read 1 (observed) |
//! | `0x0C` | `SENS_STAT` | `0x07` | 7:5 rc; 2:0 read 1 (observed) |
//! | `0x10` | `CLK_PWR_SAVE` | 0 | NESCRYPT bit 6, AES bit 7, EDES bit 12 |
//! | `0x14` | `CLK_PARK` | `0x8004_14D0` | one bit per block; drives `park{n}` |
//! | `0x18` | `PWR_SUPPLY_CTRL` | `0x2` | |
//! | `0x1C` | `PWR_SUPPLY_STAT` | `0x71` | read-only (observed) |
//! | `0x20` | `JSCR_CTRL` | 0 | kept across a warm reset |
//! | `0x24` | `PERI_VHBR_TRIM` | `0x1D` | driver-owned trim (observed value) |
//!
//! `clk-cpu` names the CPU domain derived from AutoRun. With that link,
//! CLK_CTRL selects the internal performance and average jitter rates
//! or an external CLK multiplier. The accelerator power-save bits gate
//! the core and CPU-clocked counters while the selected engine is busy.
//! Each `CLK_PARK` bit `n` drives the `park{n}` output, which a board wires to
//! that block's `park` input (bit 4 CRC, 6 NESCRYPT, 7 AES, 10 IART, 12 EDES,
//! 31 code signature), and a parked block answers every access with a bad
//! address (observed for CRC). All bits are writable: start-up code has been
//! seen to clear reserved bits 26 and 14 and write the register whole.
//!
//! # `st31.sysinfo` — IP availability (`0x4000_2880`)
//!
//! | Offset | Register | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `SYS_DIS_IP` | `0x7FBD_6A20` | set-only (observed value) |
//! | `0x04` | `SYS_MEM_SIZE` | `0x3` | set-only: 320 KiB |
//! | `0x08` | reserved | 0 | reads 0 (observed) |
//! | `0x0C` | `SYS_IART_PAD_CTRL` | `0x21` | |
//! | `0x10` | `SYS_SPARE` | 0 | trim |
//!
//! The set-only DIS_NES (bit 6) and DIS_IART (bit 10) outputs join the
//! corresponding CLK_PARK signals. A disabled register bank remains
//! inaccessible across warm reset. SYS_MEM_SIZE does not resize flash.
//!
//! # `st31.stby` — standby control (`0x4000_2780`)
//!
//! With `WKUP_IART_EN` set, `iart-wake` latches each start bit in
//! `STBY_STAT.IART_WAKEUP` and `iart-rx-active` holds the bit high during
//! reception. Writing zero clears the latch only once the hold ends.
//! The core's `sleepdeep` output tells the block when to apply the standby
//! wake mask. An ordinary WFE still sees every start bit via `wake`.
//! See `docs/platforms/st31h320.md`, "Power, reset and standby".
//!
//! # `st31.cs` — code/data signature unit (`0x3000_0000`)
//!
//! `CS_SIGN_EN` and `CS_SIGN_DIS` start and stop accumulation on any
//! write. `CS_SIGN_CODE`, `CS_GLOBAL_SIGN` and `CS_SIGN_DATA` are writable
//! only while disabled. The CPU's `signature` link supplies instruction,
//! transfer and exception events to the unit. The unit is parked
//! out of reset (`CLK_PARK[31]`).

pub(crate) mod signature;

use ::core::fmt;
use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use super::clocks::Tree;
use rsemu_core::clock::ClockControl;
use rsemu_core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use rsemu_core::error::{BusError, Result};
use rsemu_core::machine::Instance;
use rsemu_core::machine::validate::{ClassSchema, PortDir};
use rsemu_core::machine::{BindCtx, validate::PropSchema};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::value::{Endian, Width};
use rsemu_core::wire::{Drive, Level, WireId, WireSource};

use super::common::{self, Common};

/// One register's rules.
#[derive(Debug, Clone, Copy)]
pub struct Spec {
    /// Offset in the block.
    pub offset: u64,
    /// Value at power-on and warm reset.
    pub reset: u32,
    /// Bits a write sets to the written value.
    pub rw: u32,
    /// Bits a written 0 clears (a 1 leaves them).
    pub rc: u32,
    /// Bits a written 1 sets (a 0 leaves them).
    pub rs: u32,
    /// Bits that always read 1.
    pub ones: u32,
    /// A warm reset leaves the register alone.
    pub warm_keeps: bool,
    /// Special behaviour.
    pub special: Special,
}

/// Registers that are more than their bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Special {
    /// Nothing special.
    None,
    /// `CS_SIGN_EN`: any write enables; reads the enable.
    CsEnable,
    /// `CS_SIGN_DIS`: any write disables; reads 0.
    CsDisable,
    /// Writable only while the signature unit is disabled.
    CsWhileDisabled,
}

const fn reg(offset: u64, reset: u32, rw: u32) -> Spec {
    Spec {
        offset,
        reset,
        rw,
        rc: 0,
        rs: 0,
        ones: 0,
        warm_keeps: false,
        special: Special::None,
    }
}

/// A block's layout.
#[derive(Debug)]
pub struct Layout {
    /// Class name.
    pub class: &'static str,
    /// Region name.
    pub name: &'static str,
    /// Decoded window.
    pub bytes: u64,
    /// The registers.
    pub regs: &'static [Spec],
    /// The register whose bits gate peripherals via `park{n}` outputs, if any.
    pub park: Option<u64>,
    /// Whether the block has a `park` input.
    pub gated: bool,
}

/// `st31.clk`.
pub static CLK: Layout = Layout {
    class: "st31.clk",
    name: "clk",
    bytes: 0x28,
    regs: &[
        reg(0x00, 0x1f, 0x33f),
        reg(0x04, 0x111, 0x13f),
        Spec {
            ones: 0x1f00,
            ..reg(0x08, 0x1f00, 0xf0)
        },
        Spec {
            rc: 0xe0,
            ones: 0x7,
            ..reg(0x0c, 0x07, 0)
        },
        reg(0x10, 0, 0x13c0),
        reg(0x14, 0x8004_14d0, u32::MAX),
        reg(0x18, 0x2, 0x3),
        reg(0x1c, 0x71, 0),
        Spec {
            warm_keeps: true,
            ..reg(0x20, 0, 0x7)
        },
        reg(0x24, 0x1d, 0xff),
    ],
    park: Some(0x14),
    gated: false,
};

/// `st31.sysinfo`.
pub static SYSINFO: Layout = Layout {
    class: "st31.sysinfo",
    name: "sysinfo",
    bytes: 0x14,
    regs: &[
        Spec {
            rs: u32::MAX,
            warm_keeps: true,
            ..reg(0x00, 0x7fbd_6a20, 0)
        },
        Spec {
            rs: 0xf,
            warm_keeps: true,
            ..reg(0x04, 0x3, 0)
        },
        reg(0x08, 0, 0),
        reg(0x0c, 0x21, 0x23),
        reg(0x10, 0, u32::MAX),
    ],
    park: Some(0x00),
    gated: false,
};

// Separate stages let the net resolve competing external drivers and
// report contention even if firmware enables both IO0 resistors.
const PAD_PULLS: [(&str, u32, Drive); 3] = [
    ("io0-pullup", 1, Drive::WeakHigh),
    ("io0-pulldown", 2, Drive::WeakLow),
    ("clk-pulldown", 1 << 5, Drive::WeakLow),
];

const IART_WAKEUP: u32 = 1 << 2;
const WKUP_IART_EN: u32 = 1 << 8;

/// `st31.stby`.
pub static STBY: Layout = Layout {
    class: "st31.stby",
    name: "stby",
    bytes: 0x08,
    regs: &[
        Spec {
            rc: IART_WAKEUP,
            ..reg(0x00, 0, 0)
        },
        reg(0x04, WKUP_IART_EN, 0x7110),
    ],
    park: None,
    gated: false,
};

/// `st31.cs`.
pub static CS: Layout = Layout {
    class: "st31.cs",
    name: "cs",
    bytes: 0x1c,
    regs: &[
        Spec {
            special: Special::CsEnable,
            ..reg(0x00, 0, 0)
        },
        Spec {
            special: Special::CsDisable,
            ..reg(0x04, 0, 0)
        },
        reg(0x08, 0, 0x17),
        Spec {
            rc: 1,
            ..reg(0x0c, 0, 0)
        },
        Spec {
            special: Special::CsWhileDisabled,
            ..reg(0x10, 0xffff, 0xffff)
        },
        Spec {
            special: Special::CsWhileDisabled,
            ..reg(0x14, 0, u32::MAX)
        },
        Spec {
            special: Special::CsWhileDisabled,
            ..reg(0x18, 0xffff, 0xffff)
        },
    ],
    park: None,
    gated: true,
};

/// The SC000 signature monitor handle.
pub(super) const SIGNATURE: ExportId = ExportId(0x8f31);

pub(super) struct Regs {
    cs_owner: signature::Owner,
    tree: Option<Arc<Tree>>,
    layout: &'static Layout,
    common: Arc<Common>,
    values: Mutex<Vec<u32>>,
    parks: Mutex<Vec<(u32, WireSource)>>,
    pulls: Mutex<Vec<(u32, Drive, WireSource)>>,
    /// Input levels are restored by their drivers. Only real start bits
    /// are latched in the saved STBY_STAT register.
    iart_rx_active: AtomicBool,
    standby: AtomicBool,
    wake: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("class", &self.layout.class)
            .finish_non_exhaustive()
    }
}

impl Regs {
    /// Arming alone holds the status bit until the receiver is disarmed.
    /// Only a start bit latches an event that survives disarming.
    fn held(&self, values: &[u32], i: usize) -> u32 {
        if self.layout.class == STBY.class
            && i == 0
            && values[1] & WKUP_IART_EN != 0
            && self.iart_rx_active.load(Ordering::Acquire)
        {
            IART_WAKEUP
        } else {
            0
        }
    }

    fn value(&self, i: usize) -> u32 {
        let values = self.values.lock();
        values[i] | self.held(&values, i)
    }

    fn iart_start(&self) {
        let enabled = {
            let mut values = self.values.lock();
            let enabled = values[1] & WKUP_IART_EN != 0;
            if enabled {
                values[0] |= IART_WAKEUP;
            }
            enabled
        };
        // Only the edge reaches RXEV. The level can be high before WFE.
        if enabled || !self.standby.load(Ordering::Acquire) {
            let wake = self.wake.lock().clone();
            if let Some(wake) = wake {
                wake.pulse(Level::High);
            }
        }
    }

    fn index(&self, offset: u64) -> Option<usize> {
        self.layout.regs.iter().position(|s| s.offset == offset)
    }

    fn cs_enabled(&self, values: &[u32]) -> bool {
        values.first().is_some_and(|v| v & 1 != 0)
    }

    fn drive_pulls(&self) {
        if self.layout.class != SYSINFO.class {
            return;
        }
        let ctrl = self.value(self.index(0x0c).unwrap());
        let pulls = self.pulls.lock().clone();
        // Release first to avoid transient contention on direction changes.
        for (mask, _, src) in &pulls {
            if ctrl & mask == 0 {
                src.drive(Drive::HiZ);
            }
        }
        for (mask, drive, src) in pulls {
            if ctrl & mask != 0 {
                src.drive(drive);
            }
        }
    }

    fn drive_parks(&self) {
        let Some(at) = self.layout.park.and_then(|o| self.index(o)) else {
            return;
        };
        let value = self.values.lock()[at];
        let parks = self.parks.lock().clone();
        for (bit, src) in parks {
            src.set(Level::from_bool(value >> bit & 1 != 0));
        }
    }

    fn reset(&self, warm: bool) {
        {
            let mut values = self.values.lock();
            self.cs_owner.disable();
            for (v, spec) in values.iter_mut().zip(self.layout.regs) {
                if !(warm && spec.warm_keeps) {
                    *v = spec.reset;
                }
            }
        }
        self.drive_parks();
        self.drive_pulls();
        if let Some(tree) = &self.tree {
            tree.configure(self.value(0), true);
            tree.configure_nes(self.value(1));
            tree.power_save(self.value(4), false);
        }
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        let Some(i) = self.index(offset) else {
            return self.common.refuse(Some(dst), attrs);
        };
        let spec = self.layout.regs[i];
        let v = match spec.special {
            Special::CsDisable => 0,
            _ => self.value(i) | spec.ones,
        };
        common::put(dst, v);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let Some(i) = self.index(offset) else {
            return self.common.refuse(None, attrs);
        };
        let spec = self.layout.regs[i];
        let value = common::word(src);
        {
            let mut values = self.values.lock();
            match spec.special {
                Special::CsEnable => {
                    self.cs_owner.enable();
                    values[i] = 1;
                    // "cleared at next enable"
                    if let Some(stat) = self.index(0x0c) {
                        values[stat] = 0;
                    }
                }
                Special::CsDisable => {
                    self.cs_owner.disable();
                    if let Some(en) = self.index(0x00) {
                        values[en] = 0;
                    }
                }
                Special::CsWhileDisabled if self.cs_enabled(&values) => {}
                _ => {
                    let old = values[i];
                    let mut new = (old & !spec.rw) | (value & spec.rw);
                    new &= !(spec.rc & !value & !self.held(&values, i));
                    new |= spec.rs & value;
                    values[i] = new;
                }
            }
        }
        if let Some(tree) = &self.tree {
            match offset {
                0 => tree.configure(self.value(i), true),
                4 => tree.configure_nes(self.value(i)),
                0x10 => tree.power_save(self.value(i), false),
                _ => {}
            }
        }
        if offset == 0x0c {
            self.drive_pulls();
        }
        if self.layout.park == Some(offset) {
            self.drive_parks();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// One of the ST31 register blocks.
#[derive(Debug)]
pub struct RegFile {
    cpu_domain: Option<String>,
    regs: Arc<Regs>,
    region: RegionRef,
}

impl RegFile {
    /// Build the block `layout` describes.
    #[must_use]
    pub fn build(layout: &'static Layout) -> RegFile {
        Self::configured(layout, None, 27_500_000, 7_500_000)
    }

    fn configured(
        layout: &'static Layout,
        cpu_domain: Option<String>,
        autorun: u64,
        ext: u64,
    ) -> RegFile {
        let regs = Arc::new(Regs {
            cs_owner: signature::Owner::new(),
            tree: (layout.class == CLK.class).then(|| Arc::new(Tree::new(autorun, ext))),
            layout,
            common: Arc::new(Common::new()),
            values: Mutex::with_rank(
                LockRank::DEVICE,
                layout.regs.iter().map(|s| s.reset).collect(),
            ),
            parks: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            pulls: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            iart_rx_active: AtomicBool::new(false),
            standby: AtomicBool::new(false),
            wake: Mutex::with_rank(LockRank::WIRE, None),
        });
        let region = Arc::new(Region::io(
            layout.name,
            layout.bytes,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        RegFile {
            cpu_domain,
            regs,
            region,
        }
    }

    fn new(layout: &'static Layout, props: &Props) -> Result<RegFile> {
        if layout.class == CLK.class {
            let mut r = props.reader();
            let domain = r
                .optional_link("clk-cpu")?
                .map(|l| String::from(l.as_str()));
            let autorun = r.or_range("cpu-hz", 27_500_000u64, 1..=u64::from(u32::MAX))?;
            let ext = r.or_range("ext-hz", 7_500_000u64, 1..=u64::from(u32::MAX))?;
            r.finish()?;
            return Ok(Self::configured(layout, domain, autorun, ext));
        }
        props.reader().finish()?;
        Ok(RegFile::build(layout))
    }

    /// A register's value.
    #[must_use]
    pub fn value(&self, offset: u64) -> Option<u32> {
        self.regs.index(offset).map(|i| self.regs.value(i))
    }

    fn class_of(layout: &'static Layout) -> &'static DeviceClass {
        match layout.class {
            "st31.clk" => &CLK_CLASS,
            "st31.sysinfo" => &SYSINFO_CLASS,
            "st31.stby" => &STBY_CLASS,
            _ => &CS_CLASS,
        }
    }
}

impl Device for RegFile {
    fn class(&self) -> &'static DeviceClass {
        RegFile::class_of(self.regs.layout)
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.regs.reset(!kind.is_power_on());
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let values = self.regs.values.lock();
        for v in values.iter() {
            w.write_u32(*v)?;
        }
        if self.regs.layout.class == CS.class {
            self.regs.cs_owner.save(w)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        {
            let mut values = self.regs.values.lock();
            if self.regs.layout.class == CS.class {
                self.regs.cs_owner.restore(&mut values, r)?;
            } else {
                for v in values.iter_mut() {
                    *v = r.read_u32()?;
                }
            }
        }
        self.regs.drive_parks();
        self.regs.drive_pulls();
        if let Some(tree) = &self.regs.tree {
            tree.configure(self.regs.value(0), false);
            tree.configure_nes(self.regs.value(1));
            tree.power_save(self.regs.value(4), true);
        }
        Ok(())
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which == SIGNATURE && self.regs.layout.class == CS.class {
            return Some(Export::Opaque(self.regs.clone()));
        }
        if which == ExportId::CLOCK_TREE
            && let Some(tree) = &self.regs.tree
        {
            Some(Export::Opaque(tree.clone()))
        } else {
            None
        }
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        if let Some(tree) = &self.regs.tree {
            tree.attach(control);
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if self.regs.layout.class == STBY.class && port == "wake" {
            *self.regs.wake.lock() = Some(source);
            return Ok(());
        }
        if self.regs.layout.class == SYSINFO.class
            && let Some((_, mask, drive)) = PAD_PULLS.into_iter().find(|p| p.0 == port)
        {
            self.regs.pulls.lock().push((mask, drive, source));
            return Ok(());
        }
        if self.regs.layout.park.is_some()
            && let Some(bit) = port
                .strip_prefix("park")
                .and_then(|n| n.parse::<u32>().ok())
            && bit < 32
            && (self.regs.layout.class != SYSINFO.class || matches!(bit, 6 | 10))
        {
            self.regs.parks.lock().push((bit, source));
            return Ok(());
        }
        common::ok_or_unknown(
            self.regs.common.connect(port, &source),
            port,
            self.regs.layout.class,
        )
    }

    fn announce(&self, port: &str) {
        if PAD_PULLS.iter().any(|p| p.0 == port) {
            self.regs.drive_pulls();
        } else if port.starts_with("park") {
            self.regs.drive_parks();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == common::PARK && !self.regs.layout.gated {
            return None;
        }
        if self.regs.layout.class == STBY.class
            && matches!(port, "iart-wake" | "iart-rx-active" | "standby")
        {
            let start = port == "iart-wake";
            let standby = port == "standby";
            let weak = Arc::downgrade(&self.regs);
            return Some(self.regs.common.input(
                sources,
                rsemu_core::wire::Resolve::Or,
                Arc::new(move |high| {
                    let Some(regs) = weak.upgrade() else { return };
                    if start {
                        if high {
                            regs.iart_start();
                        }
                    } else if standby {
                        regs.standby.store(high, Ordering::Release);
                    } else {
                        regs.iart_rx_active.store(high, Ordering::Release);
                    }
                }),
            ));
        }
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    regs.reset(true);
                }
            })),
        )
    }
}

impl Instance for RegFile {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let (Some(name), Some(tree)) = (&self.cpu_domain, &self.regs.tree) {
            let domain =
                ctx.peer(name)?
                    .domain()
                    .ok_or_else(|| rsemu_core::error::Error::Config {
                        at: String::from(ctx.path()),
                        message: String::from(
                            "clk-cpu must have a clock domain derived from AutoRun",
                        ),
                    })?;
            let parent = ctx
                .clocks()
                .domain(domain)
                .ok()
                .and_then(|clock| clock.parent());
            tree.bind_cpu_clock(domain, parent);
        }
        Ok(())
    }
}

macro_rules! class {
    ($static:ident, $layout:ident, $version:literal, $summary:literal $(, $prop:expr)*) => {
        /// The device class.
        pub static $static: DeviceClass = DeviceClass {
            name: $layout.class,
            version: $version,
            summary: $summary,
            properties: &[$($prop),*],
            construct: |props| Ok(Box::new(RegFile::new(&$layout, props)?)),
        };
    };
}

class!(
    CLK_CLASS,
    CLK,
    1,
    "ST31 clock generator, sensor and power registers, and CLK_PARK's park outputs",
    PropertySpec {
        name: "clk-cpu",
        kind: ValueKind::Link,
        required: false,
        summary: "CPU clock domain derived directly from AutoRun"
    },
    PropertySpec {
        name: "cpu-hz",
        kind: ValueKind::Uint,
        required: false,
        summary: "AutoRun oscillator rate before the performance and jitter dividers"
    },
    PropertySpec {
        name: "ext-hz",
        kind: ValueKind::Uint,
        required: false,
        summary: "external CLK rate for EXT_CLK_EN"
    }
);
class!(
    SYSINFO_CLASS,
    SYSINFO,
    1,
    "ST31 system information: SYS_DIS_IP, SYS_MEM_SIZE and the IART pads"
);
class!(
    STBY_CLASS,
    STBY,
    1,
    "ST31 standby control: wake-up status and sources"
);
class!(
    CS_CLASS,
    CS,
    2,
    "ST31 code and data CRCs with conditional branch accumulation"
);

const ALL: [(&DeviceClass, &Layout); 4] = [
    (&CLK_CLASS, &CLK),
    (&SYSINFO_CLASS, &SYSINFO),
    (&STBY_CLASS, &STBY),
    (&CS_CLASS, &CS),
];

/// Add the four classes to a registry.
///
/// # Errors
///
/// If a name is already taken.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    for (class, _) in ALL {
        registry.add(class)?;
    }
    Ok(())
}

/// Bind the four classes.
///
/// # Errors
///
/// If a class is already bound.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    bindings.bind(CLK.class, |props| Ok(Arc::new(RegFile::new(&CLK, props)?)))?;
    bindings.bind(SYSINFO.class, |props| {
        Ok(Arc::new(RegFile::new(&SYSINFO, props)?))
    })?;
    bindings.bind(STBY.class, |props| {
        Ok(Arc::new(RegFile::new(&STBY, props)?))
    })?;
    bindings.bind(CS.class, |props| Ok(Arc::new(RegFile::new(&CS, props)?)))
}

/// The four schemas.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    ALL.iter()
        .map(|(_, layout)| {
            let mut s = ClassSchema::new(layout.class).region("").region("regs");
            if layout.class == CLK.class {
                s = s
                    .prop(PropSchema::new("clk-cpu", ValueKind::Link))
                    .prop(PropSchema::new("cpu-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
                    .prop(PropSchema::new("ext-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)));
            }
            if layout.class == STBY.class {
                s = s
                    .port("iart-wake", PortDir::In)
                    .port("iart-rx-active", PortDir::In)
                    .port("standby", PortDir::In)
                    .port("wake", PortDir::Out);
            }
            if layout.class == SYSINFO.class {
                s = s.port("park6", PortDir::Out).port("park10", PortDir::Out);
                for (port, _, _) in PAD_PULLS {
                    s = s.port(port, PortDir::Out);
                }
            } else if layout.park.is_some() {
                for name in PARK_PORTS {
                    s = s.port(name, PortDir::Out);
                }
            }
            common::ports(s, layout.gated)
        })
        .collect()
}

/// The `park{n}` outputs of `st31.clk`.
pub const PARK_PORTS: [&str; 32] = [
    "park0", "park1", "park2", "park3", "park4", "park5", "park6", "park7", "park8", "park9",
    "park10", "park11", "park12", "park13", "park14", "park15", "park16", "park17", "park18",
    "park19", "park20", "park21", "park22", "park23", "park24", "park25", "park26", "park27",
    "park28", "park29", "park30", "park31",
];

/// The name of a `park{n}` output.
#[must_use]
pub fn park_port(bit: u32) -> String {
    alloc::format!("park{bit}")
}

#[cfg(test)]
mod tests {
    mod signature;
    use super::*;

    fn peek(r: &RegFile, off: u64) -> u32 {
        let mut b = [0u8; 4];
        r.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(r: &RegFile, off: u64, v: u32) {
        r.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn a_snapshot_round_trips() {
        let c = RegFile::build(&CLK);
        poke(&c, 0x10, 1);
        poke(&c, 0x20, 5);
        crate::st31::common::assert_round_trip(&c, &RegFile::build(&CLK));
    }

    #[test]
    fn clk_reset_values_and_rules() {
        let c = RegFile::build(&CLK);
        assert_eq!(peek(&c, 0x14), 0x8004_14d0);
        assert_eq!(peek(&c, 0x1c), 0x71);
        poke(&c, 0x0c, 0);
        assert_eq!(peek(&c, 0x0c), 0x7);
        poke(&c, 0x08, 0);
        assert_eq!(peek(&c, 0x08), 0x1f00);
        poke(&c, 0x14, 0);
        assert_eq!(peek(&c, 0x14), 0);
    }

    #[test]
    fn sysinfo_is_set_only() {
        let s = RegFile::build(&SYSINFO);
        poke(&s, 0x00, 0);
        assert_eq!(peek(&s, 0x00), 0x7fbd_6a20);
        assert_eq!(peek(&s, 0x04), 3);
    }

    #[test]
    fn the_signature_unit_enables_and_locks() {
        let s = RegFile::build(&CS);
        poke(&s, 0x10, 0x1234);
        assert_eq!(peek(&s, 0x10), 0x1234);
        poke(&s, 0x00, 0);
        assert_eq!(peek(&s, 0x00), 1);
        poke(&s, 0x10, 0x5555);
        assert_eq!(peek(&s, 0x10), 0x1234);
        poke(&s, 0x04, 0);
        assert_eq!(peek(&s, 0x00), 0);
        assert_eq!(peek(&s, 0x04), 0);
    }
}
