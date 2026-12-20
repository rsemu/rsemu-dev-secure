//! ST31H320 clock selection. The CPU and timer domains are children
//! of AutoRun. The watchdog is a child of the CPU clock. No oscillator
//! is shared between chip instances.

use alloc::sync::Arc;
use alloc::vec::Vec;
use rsemu_core::clock::{ClockControl, DomainId, Rational};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};

use super::nvm::ZERO_WAIT_HZ;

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
    /// CPU or timer, using the timer's CLK_SEL encoding.
    Direct(u32),
    WatchdogCpu,
    WatchdogStable,
}

#[derive(Debug)]
struct State {
    ctrl: u32,
    domains: Vec<(DomainId, Source)>,
    control: Option<Arc<ClockControl>>,
    waits: Vec<Arc<AtomicBool>>,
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
                    ctrl: 0x1f,
                    domains: Vec::new(),
                    control: None,
                    waits: Vec::new(),
                },
            ),
        }
    }

    fn ratio(&self, ctrl: u32, source: u32) -> Ratio {
        match source {
            1 => Ratio(self.ext, self.autorun),
            2 => Ratio(1, 2),
            _ if ctrl & EXT_CLK_EN != 0 => {
                let multiplier = if ctrl & MUL == 0 { 1 } else { 2 };
                Ratio(self.ext * multiplier, self.autorun)
            }
            _ => Ratio(
                PERF[(ctrl & 15) as usize] * JITTER[((ctrl >> 4) & 3) as usize],
                4000,
            ),
        }
    }

    fn relative_rate(&self, ctrl: u32, source: Source) -> Ratio {
        match source {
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
        let Ratio(n, d) = self.ratio(self.state.lock().ctrl, 0);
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
        wait.store(self.wait(state.ctrl), Ordering::Relaxed);
        state.waits.push(wait);
    }

    pub(super) fn attach(&self, control: Arc<ClockControl>) {
        let (domains, ctrl) = {
            let mut state = self.state.lock();
            state.control = Some(control.clone());
            (state.domains.clone(), state.ctrl)
        };
        for (id, source) in domains {
            let Ratio(n, d) = self.relative_rate(ctrl, source);
            control.request(id, n, d);
        }
    }

    // Snapshot restore also restores the scheduler's exact domain rates,
    // phases and pending requests. Only rebuild the selector cache then.
    pub(super) fn configure(&self, ctrl: u32, notify: bool) {
        let (control, domains) = {
            let mut state = self.state.lock();
            let previous = state.ctrl;
            state.ctrl = ctrl;
            let wait = self.wait(ctrl);
            for enabled in &state.waits {
                enabled.store(wait, Ordering::Relaxed);
            }
            if !notify || self.ratio(previous, 0) == self.ratio(ctrl, 0) {
                return;
            }
            (state.control.clone(), state.domains.clone())
        };
        if let Some(control) = control {
            for (id, source) in domains {
                if matches!(source, Source::Direct(0) | Source::WatchdogStable) {
                    let Ratio(n, d) = self.relative_rate(ctrl, source);
                    control.request(id, n, d);
                }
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
        let (control, ctrl) = {
            let mut state = self.state.lock();
            if let Some((_, sel)) = state.domains.iter_mut().find(|(id, _)| *id == domain) {
                if *sel == source {
                    return;
                }
                *sel = source;
            } else {
                state.domains.push((domain, source));
            }
            (state.control.clone(), state.ctrl)
        };
        if notify && let Some(control) = control {
            let Ratio(n, d) = self.relative_rate(ctrl, source);
            control.request(domain, n, d);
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
