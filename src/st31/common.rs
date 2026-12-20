//! What every ST31 register block shares: how an access is checked, what a
//! bad one does, and the two pins every block takes.
//!
//! # Every register is a word
//!
//! "All registers are 32-bit and must be accessed with 32-bit loads/stores"
//! (`docs/platforms/st31h320.md`, "Overview"). The hardware notes do not say what a
//! narrower access does; this model treats it as an address the block does not
//! decode, which is the conservative reading of "must".
//!
//! # A bad address is a reset, not a fault
//!
//! On the ST31H320 an access to an address that is not a documented register
//! — a hole inside a block, a block that is absent, a block whose clock is
//! parked — does not raise a bus fault in the core. It is a security event:
//! `SEC_ICR.ADDR_ERR` is set and the chip takes a warm reset (observed, every
//! probe in the silicon measurements, "Provoked faults" and "Register
//! address map"). So a block answers such an access *successfully* (reads
//! zero, the write is dropped) and pulses its `addr-err` output, which a board
//! wires to [`st31.sec`](super::sec)'s `addr-err` input; the security block
//! logs the cause and drives the chip's reset. The core may retire an
//! instruction or two before the reset lands — the real reset is not
//! instantaneous either, and nothing on the far side of it survives.
//!
//! A **debug** access never triggers the reaction: it answers
//! [`BusError::BadAccess`] instead, so a debugger poking a hole is told so
//! and the chip is not reset under it.
//!
//! # The two pins
//!
//! * `park` (input): the block's bit in `CLK_PARK`. High is parked — the
//!   clock is stopped and any access is a bad address (observed for CRC,
//!   the silicon measurements, fault 4). With nothing wired the block is
//!   always clocked.
//! * `rst` (input): the chip's warm reset, a level held high while the chip
//!   is in reset. Each block returns to its "RST" values on the rising edge;
//!   the machine's own reset ([`Device::reset`](rsemu_core::Device::reset))
//!   is the power-on reset that takes the "POR" values.

use ::core::fmt;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use rsemu_core::device::SinkPin;
use rsemu_core::error::{BusError, Error, Result};
use rsemu_core::machine::validate::{ClassSchema, PortDir};
use rsemu_core::space::{MemAttrs, MemResult};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};

/// The name of the bad-address output every block drives.
pub const ADDR_ERR: &str = "addr-err";
/// The name of the clock-park input every gated block takes.
pub const PARK: &str = "park";
/// The name of the chip's warm reset input.
pub const RST: &str = "rst";

/// Something a block does when one of its input pins moves.
pub type PinAction = Arc<dyn Fn(bool) + Send + Sync>;

/// The state every block carries beside its registers.
pub struct Common {
    /// The block's `CLK_PARK` bit, as `park` delivers it.
    parked: AtomicBool,
    /// The bad-address output.
    addr_err: Mutex<Option<WireSource>>,
    /// Input pins the machine layer took; a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl fmt::Debug for Common {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Common")
            .field("parked", &self.parked.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Default for Common {
    fn default() -> Common {
        Common::new()
    }
}

impl Common {
    /// A clocked block with nothing wired.
    #[must_use]
    pub fn new() -> Common {
        Common {
            parked: AtomicBool::new(false),
            addr_err: Mutex::with_rank(LockRank::WIRE, None),
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        }
    }

    /// Whether `CLK_PARK` has the block's clock stopped.
    #[must_use]
    pub fn parked(&self) -> bool {
        self.parked.load(Ordering::Acquire)
    }

    /// Report a bad address: pulse `addr-err`.
    ///
    /// **Never call with a block lock held** — the security block resets every
    /// block on the chip, this one included, from inside the pulse.
    pub fn bad_address(&self) {
        let source = self.addr_err.lock().clone();
        if let Some(source) = source {
            source.pulse(Level::High);
        }
    }

    /// The answer to an access the block does not decode.
    ///
    /// A debug access is refused; a guest access is answered (a read with
    /// zeros) and pulses `addr-err`.
    pub fn refuse(&self, dst: Option<&mut [u8]>, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if let Some(dst) = dst {
            dst.fill(0);
        }
        self.bad_address();
        Ok(())
    }

    /// Check an access before it is decoded: a word, and a clocked block.
    ///
    /// `Ok(true)` decodes it, `Ok(false)` means it was refused and already
    /// answered, `Err` is what a debug access gets back.
    pub fn admit(
        &self,
        len: usize,
        offset: u64,
        dst: Option<&mut [u8]>,
        attrs: MemAttrs,
    ) -> ::core::result::Result<bool, BusError> {
        if len != 4 || offset & 3 != 0 || self.parked() {
            self.refuse(dst, attrs)?;
            return Ok(false);
        }
        Ok(true)
    }

    /// `connect` for the outputs every block has. Returns `false` for a port
    /// it does not know, so the block can try its own.
    pub fn connect(&self, port: &str, source: &WireSource) -> bool {
        if port == ADDR_ERR {
            *self.addr_err.lock() = Some(source.clone());
            true
        } else {
            false
        }
    }

    /// `sink` for the inputs every block has: `park`, and `rst` with the
    /// block's warm-reset action.
    pub fn sink(
        this: &Arc<Common>,
        port: &str,
        sources: &[WireId],
        warm_reset: Option<PinAction>,
    ) -> Option<SinkPin> {
        match port {
            PARK => Some(Common::park_pin(this, sources)),
            RST => warm_reset.map(|action| this.input(sources, Resolve::Or, action)),
            _ => None,
        }
    }

    /// An input pin that calls `action` with the resolved level on every
    /// change of it.
    pub fn input(&self, sources: &[WireId], resolve: Resolve, action: PinAction) -> SinkPin {
        let pin = Arc::new(InputPin {
            inputs: FanIn::new(sources),
            resolve,
            last: AtomicBool::new(resolve.idle().is_high()),
            action,
        });
        self.pins.lock().push(Arc::clone(&pin));
        SinkPin { sink: pin, line: 0 }
    }

    /// The `park` input, for a block held in an `Arc` so the pin can reach the
    /// flag.
    pub fn park_pin(this: &Arc<Common>, sources: &[WireId]) -> SinkPin {
        let weak = Arc::downgrade(this);
        this.input(
            sources,
            Resolve::Or,
            Arc::new(move |high| {
                if let Some(common) = weak.upgrade() {
                    common.parked.store(high, Ordering::Release);
                }
            }),
        )
    }

    /// The error a `connect` for an unknown port returns.
    #[must_use]
    pub fn unknown_port(port: &str, class: &str) -> Error {
        Error::Config {
            at: String::from(port),
            message: alloc::format!("`{class}` has no output called `{port}`"),
        }
    }
}

/// An input pin that runs an action on every change of its resolved level.
pub struct InputPin {
    inputs: FanIn,
    resolve: Resolve,
    last: AtomicBool,
    action: PinAction,
}

impl fmt::Debug for InputPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InputPin")
            .field("level", &self.last.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl WireSink for InputPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(self.resolve).is_high();
        if self.last.swap(high, Ordering::AcqRel) != high {
            (self.action)(high);
        }
    }
}

/// Add the ports every block has to a schema.
#[must_use]
pub fn ports(schema: ClassSchema, gated: bool) -> ClassSchema {
    let schema = schema.port(ADDR_ERR, PortDir::Out).port(RST, PortDir::In);
    if gated {
        schema.port(PARK, PortDir::In)
    } else {
        schema
    }
}

/// The little-endian word an access carries.
#[must_use]
pub fn word(src: &[u8]) -> u32 {
    let mut w = [0u8; 4];
    for (slot, b) in w.iter_mut().zip(src) {
        *slot = *b;
    }
    u32::from_le_bytes(w)
}

/// Put `value` into a read's destination.
pub fn put(dst: &mut [u8], value: u32) {
    for (slot, b) in dst.iter_mut().zip(value.to_le_bytes()) {
        *slot = b;
    }
}

/// Map a `Result` from a block helper to the error type `connect` uses.
pub fn ok_or_unknown(known: bool, port: &str, class: &str) -> Result<()> {
    if known {
        Ok(())
    } else {
        Err(Common::unknown_port(port, class))
    }
}

/// The lock-free surface a lazily advanced block publishes to the scheduler,
/// and the catch-up protocol around a guest access (rsemu `core::sched`,
/// §4.2): sync to where the accessor stands before the access, settle at the
/// block's next event after it.
#[derive(Debug)]
pub struct Lazy {
    /// The catch-up handle.
    pub link: rsemu_core::sched::LazyLink,
    tick: rsemu_core::sync::AtomicU64,
    next: rsemu_core::sync::AtomicU64,
}

impl Default for Lazy {
    fn default() -> Lazy {
        Lazy::new()
    }
}

impl Lazy {
    /// Nothing attached, at tick 0, no event.
    #[must_use]
    pub fn new() -> Lazy {
        Lazy {
            link: rsemu_core::sched::LazyLink::new(),
            tick: rsemu_core::sync::AtomicU64::new(0),
            next: rsemu_core::sync::AtomicU64::new(u64::MAX),
        }
    }

    /// Republish the block's position and its next event (absolute tick).
    pub fn publish(&self, tick: u64, next: Option<u64>) {
        self.tick.store(tick, Ordering::Relaxed);
        self.next.store(next.unwrap_or(u64::MAX), Ordering::Relaxed);
    }

    /// Where the block stands.
    #[must_use]
    pub fn tick(&self) -> u64 {
        self.tick.load(Ordering::Relaxed)
    }

    /// The next event, as the scheduler is told it.
    #[must_use]
    pub fn next(&self) -> Option<u64> {
        match self.next.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// Before a guest access: catch up, and return the tick the accessor
    /// stands at if the block must be advanced there by hand.
    pub fn sync(&self, attrs: MemAttrs) -> Option<u64> {
        if attrs.debug {
            return None;
        }
        let at = self.link.accessor_tick(attrs.requester.0);
        self.link.sync(self.tick());
        at
    }

    /// Before a wire-driven change: catch up.
    pub fn sync_marked(&self) {
        self.link.sync_marked(self.tick());
    }

    /// After a guest access.
    pub fn settle(&self) {
        self.link.settle(self.next());
    }

    /// `Device::attach_lazy`.
    pub fn attach(&self, handle: rsemu_core::sched::LazyHandle) {
        handle.read_at_readers();
        self.link.attach(handle);
    }
}

/// `floor(t * num / den)`: how many ticks of a clock `num/den` times the
/// domain's rate have passed by domain tick `t`.
#[must_use]
pub fn scale_down(t: u64, num: u64, den: u64) -> u64 {
    ((u128::from(t) * u128::from(num)) / u128::from(den)) as u64
}

/// The first domain tick at which [`scale_down`] reaches `count`.
#[must_use]
pub fn scale_up(count: u64, num: u64, den: u64) -> u64 {
    let n = u128::from(count) * u128::from(den);
    n.div_ceil(u128::from(num)).min(u128::from(u64::MAX)) as u64
}

/// A device's snapshot, as the machine would write it.
#[cfg(test)]
pub(crate) fn snapshot(dev: &dyn rsemu_core::device::Device) -> Vec<u8> {
    use rsemu_core::state::{MachineShape, StateWriter};
    let class = dev.class();
    let mut shape = MachineShape::new();
    shape.add_device("dev", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// What every block's snapshot test asserts: `saved` (driven away from its
/// reset state by the caller) loads into `restored` (fresh), and the
/// restored block saves byte for byte what the original did.
#[cfg(test)]
pub(crate) fn assert_round_trip(
    saved: &dyn rsemu_core::device::Device,
    restored: &dyn rsemu_core::device::Device,
) {
    use rsemu_core::state::{Migrations, StateReader};
    let bytes = snapshot(saved);
    assert_ne!(
        bytes,
        snapshot(restored),
        "the state under test is the reset state: the test proves nothing"
    );
    let class = saved.class();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dev", class.name, class.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    restored.after_load();
    assert_eq!(
        snapshot(restored),
        bytes,
        "{} does not round-trip",
        class.name
    );
}

/// A link from an accelerator's busy signal to CLK_PWR_SAVE.
#[derive(Debug)]
struct PowerSave {
    generator: String,
    mask: u32,
    tree: Mutex<Option<Arc<super::clocks::Tree>>>,
}

/// A single operation in flight. Devices constructed without a clock keep
/// synchronous completion. The machine supplies a clock at bind time.
#[derive(Debug, Default)]
pub(super) struct OperationClock {
    pub(super) lazy: Lazy,
    clocked: AtomicBool,
    power: Option<PowerSave>,
}

impl OperationClock {
    pub(super) fn accelerator(generator: Option<String>, mask: u32) -> Self {
        Self {
            power: generator.map(|generator| PowerSave {
                generator,
                mask,
                tree: Mutex::with_rank(LockRank::LEAF, None),
            }),
            ..Self::default()
        }
    }

    pub(super) fn bind(&self, ctx: &rsemu_core::machine::BindCtx<'_>) -> Result<()> {
        self.set_clocked(ctx.domain().is_some());
        if let Some(power) = &self.power {
            let tree = ctx.export_as(&power.generator, rsemu_core::device::ExportId::CLOCK_TREE)?;
            *power.tree.lock() = Some(tree);
        }
        Ok(())
    }

    pub(super) fn tree(&self) -> Option<Arc<super::clocks::Tree>> {
        self.power.as_ref()?.tree.lock().clone()
    }

    fn signal_busy(&self, restoring: bool) {
        if let (Some(power), Some(tree)) = (&self.power, self.tree()) {
            tree.engine_busy(power.mask, self.busy(), restoring);
        }
    }

    pub(super) fn set_clocked(&self, on: bool) {
        self.clocked.store(on, Ordering::Relaxed);
    }

    pub(super) fn clocked(&self) -> bool {
        self.clocked.load(Ordering::Relaxed)
    }

    pub(super) fn busy(&self) -> bool {
        self.lazy.next().is_some()
    }

    /// Called under the device's register lock. True means completion
    /// was scheduled and the result must wait for advance_to.
    pub(super) fn schedule(&self, cycles: u64) -> bool {
        if !self.clocked() || cycles == 0 {
            return false;
        }
        let now = self.lazy.tick();
        // u64::MAX denotes idle in Lazy.
        let end = now.saturating_add(cycles).min(u64::MAX - 1);
        if end <= now {
            return false;
        }
        self.lazy.publish(now, Some(end));
        self.signal_busy(false);
        true
    }

    pub(super) fn cancel(&self) {
        self.lazy.publish(self.lazy.tick(), None);
        self.signal_busy(false);
    }

    pub(super) fn advance(&self, tick: u64) -> bool {
        let next = self.lazy.next();
        let due = next.is_some_and(|end| end <= tick);
        self.lazy
            .publish(tick.max(self.lazy.tick()), if due { None } else { next });
        if due {
            self.signal_busy(false);
        }
        due
    }

    pub(super) fn save(&self, w: &mut impl rsemu_core::state::Sink) -> Result<()> {
        w.write_u64(self.lazy.tick())?;
        w.write_u64(self.lazy.next().unwrap_or(u64::MAX))
    }

    pub(super) fn load<'a>(&self, r: &mut impl rsemu_core::state::Source<'a>) -> Result<()> {
        let tick = r.read_u64()?;
        let end = r.read_u64()?;
        if end != u64::MAX && (end <= tick || !self.clocked()) {
            return Err(Error::State("invalid ST31 operation deadline".into()));
        }
        self.lazy.publish(tick, (end != u64::MAX).then_some(end));
        self.signal_busy(true);
        Ok(())
    }
}

/// V1 blocks always completed synchronously. Start them idle.
pub(crate) fn untimed_operation(
    r: &mut rsemu_core::state::ChunkReader<'_>,
    out: &mut Vec<u8>,
) -> Result<()> {
    use rsemu_core::state::Source;
    out.extend_from_slice(r.take(r.remaining())?);
    OperationClock::default().save(out)
}

#[cfg(test)]
#[test]
fn synchronous_snapshots_upgrade_to_idle_devices() {
    use alloc::borrow::Cow;
    use rsemu_core::machine::Catalog;
    use rsemu_core::state::StateReader;

    let mut catalog = Catalog::new();
    crate::register(&mut catalog).unwrap();
    for (image, old_len) in [
        (snapshot(&super::aes::Aes::build()), 59),
        (snapshot(&super::edes::Edes::build(7)), 46),
    ] {
        let reader = StateReader::new(&image).unwrap();
        let (class, version, data) = reader.load_raw("dev").unwrap();
        let upgraded = catalog
            .migrations()
            .upgrade(class, 1, version, Cow::Borrowed(&data[..old_len]))
            .unwrap();
        assert_eq!(upgraded.as_ref(), data);
    }
}
