//! A stand-in for the vendor system area, `0x0080_0000`–`0x0080_6FFF`,
//! for a board that has no image of it.
//!
//! The area is ST's: the traceability data written at manufacturing and the
//! "system flash" code the boot ROM and the vendor loader run, including the
//! service table at `0x0080_6E90` that firmware calls to erase and program
//! its flash (`docs/platforms/st31h320.md`, "Vendor services"). An image of it is
//! not something to redistribute, so `st31.nvm` builds this instead when no
//! `sys-image` is given:
//!
//! * **Traceability** (`0x0080_0000`, `docs/platforms/st31h320.md`, "Traceability"): a
//!   serial number drawn from the board's seed, product ID `00 DE`, test and
//!   module dates, the shield counters at `0xFFFF_FFFF` ("no event"), the
//!   bytes that read the same on every chip measured, and `0xFF` elsewhere.
//! * **The service table** (`0x0080_6E90`, 25 four-byte slots): `b .; nop`
//!   invokes the handlers in [`st31.core`](super::core). The idle hook
//!   branches to a short Thumb routine so the core executes WFE itself.
//!   The program and erase handlers return through a Thumb status poll
//!   if the controller is busy. A registered delay runs as guest Thumb
//!   code from that poll or from the explicit busy wait.
//! * Everything else is erased (`0xFF`).

use alloc::vec::Vec;

/// Where the service table goes, as an offset into the area.
const TABLE_AT: usize = 0x6e90;
/// How many slots it has.
const SLOTS: usize = 25;

/// A synthetic idle routine for slot 21. Running the sleep instruction
/// through the CPU preserves its event register, interrupt arbitration,
/// sleep outputs and snapshot state. No host-side wait loop is needed.
/// The sensor model has no transient analog state to switch or restore.
const IDLE_AT: usize = 0x6f00;
const IDLE: &[u16] = &[
    0xb5f0, // push {r4-r7,lr}
    0xf3ef, 0x8710, 0xb672, // mrs r7,PRIMASK; cpsid i
    0x4815, 0x6944, // r0 = CLK; r4 = CLK_PARK
    0x0561, 0xd422, // return if parked (bit 10)
    0x4914, 0x688a, // r1 = IART; r2 = IART_CTRL
    0x07d2, 0xd01e, // return if the receiver is stopped
    0x6805, 0x6a06, // save CLK_CTRL and JSCR_CTRL in r5 and r6
    0x2240, 0x4322, 0x6142, // park NESCRYPT
    0x2200, 0x6202, // JSCR_CTRL = 0
    0xbf40, 0xbf20, // sev; wfe: consume a stale event before checking input
    0x690a, 0x2340, 0x421a, 0xd0fb, // wait for IART_STAT.NO_TX
    0x23bd, 0x421a, 0xd10b, // skip sleep on RX_FULL or a receive error
    0x6a8a, 0x2a00, 0xd108, // or any data in the RAM buffer
    0x2205, 0x6002, // CLK_CTRL = 25% profile
    0x4909, 0x680a, // r1 = SCR; r2 = saved SCR
    0x2304, 0x4313, 0x600b, // SCR |= SLEEPDEEP
    0xbf20, 0x600a, // wfe; restore SCR
    0x6005, 0x6206, 0x6144, // restore CLK_CTRL, JSCR_CTRL, CLK_PARK
    0xf387, 0x8810, // msr PRIMASK,r7
    0x2000, 0xbdf0, 0, // movs r0,#0; pop {r4-r7,pc}; align
    0x5580, 0x4000, // CLK
    0x2500, 0x4000, // IART
    0xed10, 0xe000, // SCR
];

/// Finish a program or erase service without replaying its stores. The
/// guest's PC and LR carry this wait across preemption and snapshots.
pub(super) const FLASH_WAIT_AT: usize = 0x6f80;
const FLASH_WAIT: &[u16] = &[
    0x4903, // ldr r1, =FSTAT
    0x6808, // poll: ldr r0, [r1]
    0x0642, // lsls r2, r0, #25 (ready to N)
    0xd5fc, // bpl poll
    0x4902, // ldr r1, =error mask
    0x4008, // ands r0, r1
    0x4770, // bx lr
    0xbf00, // align
    0x2404, 0x4000, // FSTAT
    0x0288, 0, // error mask
];

/// The event wait retains the status mask in r0. On any wake, branch
/// back to slot 18 to retest it, including after an unrelated interrupt.
pub(super) const FLASH_EVENT_AT: usize = 0x6fa0;
const RETRY_18: isize = TABLE_AT as isize + 4 * 18 - (FLASH_EVENT_AT as isize + 6);
const FLASH_EVENT: &[u16] = &[
    0xbf20,                                   // wfe
    0xe000 | ((RETRY_18 / 2) as u16 & 0x7ff), // b slot18
];

/// Two entries share a stack frame. A program or erase waits for READY
/// and returns the error bits. Slot 19 calls once and retries its mask.
/// Keep FLASH_WAIT intact for calls without a callback and for snapshots
/// already in the original loop.
pub(super) const FLASH_DELAY_AT: usize = 0x6e00;
pub(super) const MASK_DELAY_AT: usize = FLASH_DELAY_AT + 6;
pub(super) const LOAD_CALLBACK_AT: usize = FLASH_DELAY_AT + 0x24;
const FLASH_DELAY: &[u16] = &[
    0xb5ff, 0x2000, 0xe001, // push {r0-r7,lr}, r0 = 0 (program or erase), b setup
    0xb5ff, 0x2001, // push {r0-r7,lr}, r0 = 1 (retry slot 19)
    0x4641, 0x464a, 0x4653, 0x465c, 0x4665, // setup: save r8-r12 in r1-r5
    0xb43f, // push {r0-r5}
    0x4669, 0x466a, 0x2304, 0x439a, 0x4695, // r1 = sp, sp &= ~4
    0xb403, 0x46c0, // push {mode, unaligned sp}, nop
    0xe7fe, 0x46c0, // again: st31.core loads the current callback into r3
    0x2b00, 0xd001, // cmp r3,#0, skip a cleared callback
    0x2040, 0x4798, // movs r0,#64, blx r3
    0x9800, 0x2800, 0xd107, // ldr r0,[sp], nonzero mode goes to restore
    0x490c, 0x6808, 0x0642, 0xd5f2, // r0 = FSTAT, repeat while READY is clear
    0x490b, 0x4008, 0x9901, 0x6188, // replace saved r0 with FSTAT & error mask
    0x9901, 0x468d, 0xbc3f, // restore: sp = [sp,#4], pop {r0-r5}
    0x4688, 0x4691, 0x469a, 0x46a3, 0x46ac, // restore r8-r12
    0x2800, 0x9908, 0x468e, // cmp mode,#0, restore lr from [sp,#32]
    0xbcff, 0xb001, // pop {r0-r7}, add sp,#4
    0xd000, 0xe03b, 0x4770, 0, // retry slot 19 for nonzero mode, else bx lr
    0x2404, 0x4000, // FSTAT
    0x0288, 0, // error mask
];

/// The 28 KiB area for a board seeded with `seed`.
#[must_use]
pub fn build(seed: u64) -> Vec<u8> {
    let mut area = alloc::vec![0xffu8; super::nvm::SYS_BYTES as usize];
    // Traceability, docs/platforms/st31h320.md, "Traceability".
    let serial = rsemu_core::rand::derive_seed(seed, "st31-serial").to_be_bytes();
    area[0x00..0x07].copy_from_slice(&serial[1..8]);
    area[0x07..0x09].copy_from_slice(&[0x00, 0xde]);
    area[0x09] = 0x03;
    area[0x0a..0x0c].copy_from_slice(&[0x72, 0x98]);
    area[0x0c..0x0e].copy_from_slice(&[0x00, 0x00]);
    area[0x0e..0x10].copy_from_slice(&[0x73, 0x12]);
    area[0x2c..0x40].copy_from_slice(&[
        0x05, 0x01, 0x08, 0x05, 0x30, 0x51, 0x41, 0xff, 0x72, 0x98, 0x65, 0x66, 0, 0, 0, 0, 0, 0,
        0, 0,
    ]);
    area[0x6a..0x6c].copy_from_slice(&[0x2e, 0xfb]);
    for slot in 0..SLOTS {
        let at = TABLE_AT + 4 * slot;
        area[at..at + 2].copy_from_slice(&super::core::SPIN.to_le_bytes());
        area[at + 2..at + 4].copy_from_slice(&0x46c0u16.to_le_bytes());
    }
    let slot = TABLE_AT + 4 * 21;
    let branch = 0xe000u16 | ((IDLE_AT - slot - 4) / 2) as u16;
    area[slot..slot + 2].copy_from_slice(&branch.to_le_bytes());
    for (at, code) in [
        (IDLE_AT, IDLE),
        (FLASH_WAIT_AT, FLASH_WAIT),
        (FLASH_EVENT_AT, FLASH_EVENT),
        (FLASH_DELAY_AT, FLASH_DELAY),
    ] {
        for (dst, op) in area[at..].as_chunks_mut::<2>().0.iter_mut().zip(code) {
            dst.copy_from_slice(&op.to_le_bytes());
        }
    }
    area
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traceability_and_parked_slots() {
        let a = build(1);
        assert_eq!(&a[7..9], &[0x00, 0xde]);
        assert_eq!(&a[0x6e9c..0x6ea0], &[0xfe, 0xe7, 0xc0, 0x46]);
        assert_eq!(a[0x6c00], 0xff);
    }
}
