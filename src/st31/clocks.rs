//! ST31H320 clock selection. The CPU and timer domains are children
//! of AutoRun. The watchdog is a child of the CPU clock. No oscillator
//! is shared between chip instances.

use alloc::sync::Arc;
use alloc::vec::Vec;
use rsemu_core::clock::{ClockControl, DomainId, Rational};
use rsemu_core::device::PropertySpec;
use rsemu_core::props::ValueKind;
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};

use super::nvm::ZERO_WAIT_HZ;

pub(super) const POWER_LINK: PropertySpec = PropertySpec {
    name: "clk-gen",
    kind: ValueKind::Link,
    required: false,
    summary: "ST31 clock generator controlling accelerator power save",
};

pub(super) const PS_NES: u32 = 1 << 6;
const NES_REDUCED: u32 = 1 << 8;
const EXT_CLK_EN: u32 = 1 << 8;
const MUL: u32 = 1 << 9;

// The performance divider in units of 2.5%, and mean oscillator
// throughput in percent. No random perturbation of individual edges.
const PERF: [u64; 16] = [3, 4, 5, 6, 8, 10, 12, 14, 16, 18, 20, 24, 28, 32, 36, 40];
const JITTER: [u64; 4] = [100, 97, 95, 91];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Ratio(u64, u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    /// Shared rate for the core, accelerators and other peripherals.
    CpuClock,
    /// Timer source, using the timer's CLK_SEL encoding.
    Direct(u32),
    WatchdogCpu,
    WatchdogStable,
}

impl Source {
    fn follows_core(self) -> bool {
        matches!(self, Self::Direct(0) | Self::WatchdogCpu)
    }
}

#[derive(Debug)]
struct State {
    core: Option<DomainId>,
    autorun_domain: Option<DomainId>,
    nes_ctrl: u32,
    power_save: u32,
    busy: u32,
    ctrl: u32,
    domains: Vec<(DomainId, Source)>,
    control: Option<Arc<ClockControl>>,
    waits: Vec<Arc<AtomicBool>>,
}

impl State {
    // Select the 20% performance divider while NESCRYPT is active.
    // Retain the programmed divider for readback and automatic return.
    fn cpu_ctrl(&self) -> u32 {
        if self.busy & PS_NES != 0 && self.power_save & PS_NES == 0 {
            (self.ctrl & !15) | 4
        } else {
            self.ctrl
        }
    }

    fn paused(&self) -> bool {
        self.power_save & self.busy != 0
    }
}

/// Bind-time links from a clock generator to the CPU, counters and flash.
#[derive(Debug)]
pub(super) struct Tree {
    autorun: u64,
    ext: u64,
    state: Mutex<State>,
}

impl Tree {
    pub(super) fn new(autorun: u64, ext: u64) -> Self {
        Self {
            autorun,
            ext,
            state: Mutex::with_rank(
                LockRank::LEAF,
                State {
                    core: None,
                    autorun_domain: None,
                    nes_ctrl: 0x111,
                    power_save: 0,
                    busy: 0,
                    ctrl: 0x1f,
                    domains: Vec::new(),
                    control: None,
                    waits: Vec::new(),
                },
            ),
        }
    }

    fn performance(ctrl: u32) -> Ratio {
        Ratio(
            PERF[(ctrl & 15) as usize] * JITTER[((ctrl >> 4) & 3) as usize],
            4000,
        )
    }

    // NESCRYPT runs independently of CLK_CTRL. Convert the total duration
    // to AutoRun ticks, rounding up once, even for the faster oscillator.
    pub(super) fn nes_ticks(&self, cycles: u64) -> u64 {
        let ctrl = self.state.lock().nes_ctrl;
        let Ratio(n, d) = Self::performance(ctrl);
        // The independent oscillator averages about 1.4 times the
        // reduced-performance source, which runs at twice AutoRun.
        let (mul, div) = if ctrl & NES_REDUCED != 0 {
            (2, 1)
        } else {
            (14, 5)
        };
        (cycles * d * div).div_ceil(n * mul)
    }

    pub(super) fn configure_nes(&self, ctrl: u32) {
        self.state.lock().nes_ctrl = ctrl;
    }

    fn ratio(&self, ctrl: u32, source: u32) -> Ratio {
        match source {
            1 => Ratio(self.ext, self.autorun),
            2 => Ratio(1, 2),
            _ if ctrl & EXT_CLK_EN != 0 => {
                let multiplier = if ctrl & MUL == 0 { 1 } else { 2 };
                Ratio(self.ext * multiplier, self.autorun)
            }
            _ => Self::performance(ctrl),
        }
    }

    fn relative_rate(&self, ctrl: u32, source: Source) -> Ratio {
        match source {
            Source::CpuClock => self.ratio(ctrl, 0),
            Source::Direct(sel) => self.ratio(ctrl, sel),
            Source::WatchdogCpu => Ratio(1, 1),
            Source::WatchdogStable => {
                // Keep the original CPU parent so snapshots retain valid
                // domain phases. Divide AutoRun/2 by the current CPU rate.
                let Ratio(n, d) = self.ratio(ctrl, 0);
                Ratio(d, 2 * n)
            }
        }
    }

    /// The same selected frequency used to clock the NVM domain.
    pub(super) fn cpu_rate(&self) -> Rational {
        let Ratio(n, d) = self.ratio(self.state.lock().cpu_ctrl(), 0);
        Rational::integer(self.autorun)
            .checked_scale(n, d)
            .expect("both clock inputs fit in 32 bits")
    }

    fn wait(&self, ctrl: u32) -> bool {
        let Ratio(n, d) = self.ratio(ctrl, 0);
        u128::from(self.autorun) * u128::from(n) > u128::from(ZERO_WAIT_HZ) * u128::from(d)
    }

    pub(super) fn attach_flash(&self, wait: Arc<AtomicBool>) {
        let mut state = self.state.lock();
        wait.store(self.wait(state.cpu_ctrl()), Ordering::Relaxed);
        state.waits.push(wait);
    }

    pub(super) fn attach(&self, control: Arc<ClockControl>) {
        let (domains, ctrl) = {
            let mut state = self.state.lock();
            state.control = Some(control.clone());
            (state.domains.clone(), state.cpu_ctrl())
        };
        for (id, source) in domains {
            let Ratio(n, d) = self.relative_rate(ctrl, source);
            control.request(id, n, d);
        }
    }

    // Snapshot restore also restores the scheduler's exact domain rates,
    // phases and pending requests. Only rebuild the selector cache then.
    pub(super) fn configure(&self, ctrl: u32, notify: bool) {
        self.update(!notify, |state| state.ctrl = ctrl);
    }

    pub(super) fn bind_cpu_clock(&self, domain: DomainId, parent: Option<DomainId>) {
        self.state.lock().autorun_domain = parent;
        self.set_source(domain, Source::CpuClock, false);
    }

    pub(super) fn autorun_domain(&self) -> Option<DomainId> {
        self.state.lock().autorun_domain
    }

    pub(super) fn bind_core(&self, domain: DomainId) {
        self.state.lock().core = Some(domain);
    }

    pub(super) fn power_save(&self, mask: u32, restoring: bool) {
        self.update(restoring, |state| state.power_save = mask);
    }

    pub(super) fn engine_busy(&self, mask: u32, busy: bool, restoring: bool) {
        self.update(restoring, |state| {
            if busy {
                state.busy |= mask;
            } else {
                state.busy &= !mask;
            }
        });
    }

    // Keep the shared CPU clock running so the engines can finish. Stop
    // only the core and the counters currently clocked with it. The gate
    // is derived from the saved enable bits and operation deadlines.
    fn update(&self, restoring: bool, change: impl FnOnce(&mut State)) {
        let (control, core, domains, gate, rate) = {
            let mut state = self.state.lock();
            let was_paused = state.paused();
            let previous = state.cpu_ctrl();
            change(&mut state);
            let ctrl = state.cpu_ctrl();
            let changed = self.ratio(previous, 0) != self.ratio(ctrl, 0);
            if changed {
                let wait = self.wait(ctrl);
                for enabled in &state.waits {
                    enabled.store(wait, Ordering::Relaxed);
                }
            }
            // A snapshot includes rates and phases but the gate is
            // reconstructed from the saved mask and busy deadlines.
            let gate = (restoring || was_paused != state.paused()).then(|| state.paused());
            let rate = (changed && !restoring).then_some(ctrl);
            if rate.is_none() && gate.is_none() {
                return;
            }
            let Some(control) = state.control.clone() else {
                return;
            };
            (control, state.core, state.domains.clone(), gate, rate)
        };
        if let (Some(core), Some(pause)) = (core, gate) {
            control.request_gate(core, pause);
        }
        for (id, source) in domains {
            if let Some(ctrl) = rate
                && matches!(
                    source,
                    Source::CpuClock | Source::Direct(0) | Source::WatchdogStable
                )
            {
                let Ratio(n, d) = self.relative_rate(ctrl, source);
                control.request(id, n, d);
            }
            if let Some(pause) = gate
                && source != Source::CpuClock
            {
                control.request_gate(id, pause && source.follows_core());
            }
        }
    }

    pub(super) fn select(&self, domain: DomainId, source: u32, notify: bool) {
        self.set_source(domain, Source::Direct(source), notify);
    }

    pub(super) fn select_watchdog(&self, domain: DomainId, stable: bool, notify: bool) {
        let source = if stable {
            Source::WatchdogStable
        } else {
            Source::WatchdogCpu
        };
        self.set_source(domain, source, notify);
    }

    fn set_source(&self, domain: DomainId, source: Source, notify: bool) {
        let (control, ctrl, paused) = {
            let mut state = self.state.lock();
            if let Some((_, sel)) = state.domains.iter_mut().find(|(id, _)| *id == domain) {
                // The watchdog restores its selector before CLK_CTRL
                // is known, then reapplies the relative STABLE rate.
                if *sel == source && !(notify && source == Source::WatchdogStable) {
                    return;
                }
                *sel = source;
            } else {
                state.domains.push((domain, source));
            }
            (state.control.clone(), state.cpu_ctrl(), state.paused())
        };
        if let Some(control) = control {
            if notify {
                let Ratio(n, d) = self.relative_rate(ctrl, source);
                control.request(domain, n, d);
            }
            if paused && source != Source::CpuClock {
                control.request_gate(domain, source.follows_core());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn performance_jitter_and_external_clock_select_the_expected_rates() {
        let tree = Tree::new(27_500_000, 7_500_000);
        let expected = [
            75, 100, 125, 150, 200, 250, 300, 350, 400, 450, 500, 600, 700, 800, 900, 1000,
        ];
        for (i, permille) in expected.into_iter().enumerate() {
            assert_eq!(tree.ratio(i as u32, 0), Ratio(permille * 4, 4000));
        }
        assert_eq!(tree.ratio(0x1a, 0), Ratio(1940, 4000));
        assert_eq!(tree.ratio(0x2f, 0), Ratio(3800, 4000));
        assert_eq!(tree.ratio(0x3f, 0), Ratio(3640, 4000));
        assert_eq!(tree.ratio(0x20f, 0), Ratio(4000, 4000));
        assert_eq!(tree.ratio(0x10f, 0), Ratio(7_500_000, 27_500_000));
        assert_eq!(tree.ratio(0x33f, 0), Ratio(15_000_000, 27_500_000));
        let wait = Arc::new(AtomicBool::new(false));
        tree.attach_flash(wait.clone());
        assert!(wait.load(Ordering::Relaxed));
        for ctrl in [0x1a, 0x10f, 0x33f] {
            tree.configure(ctrl, true);
            assert!(!wait.load(Ordering::Relaxed));
            assert_eq!(tree.ratio(ctrl, 1), Ratio(7_500_000, 27_500_000));
            assert_eq!(tree.ratio(ctrl, 2), Ratio(1, 2));
        }
        tree.configure(0x0f, false);
        assert!(wait.load(Ordering::Relaxed));
    }
}
