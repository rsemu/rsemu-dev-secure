//! Execute synthetic Thumb sequences and check the three accumulators.

use super::*;

const CS: u32 = 0x3000_0000;
const STAT: u32 = CS + 0x0c;
const CODE: u32 = CS + 0x10;
const GLOBAL: u32 = CS + 0x14;
const DATA: u32 = CS + 0x18;

fn probe(control: u16, body: &[u16]) -> Vec<u8> {
    // Unpark the signature unit.
    let mut code = vec![1, 0x4c, 0, 0x25, 0x25, 0x60, 1, 0xe0, 0x94, 0x55, 0, 0x40];
    for op in [
        0x2003,
        0x0700, // r0 = CS
        0x2202,
        0x0712, // r2 = RAM
        0x238d,
        0x6013, // store a test word
        0x2100 | control,
        0x6081, // write CTRL
        0x6001, // enable
    ]
    .into_iter()
    .chain(body.iter().copied())
    .chain([
        0x6041, // disable
        0xe7fe, // park
    ]) {
        code.extend(op.to_le_bytes());
    }
    code
}

#[test]
fn signs_instruction_halfwords_and_actual_transfers_independently() {
    // MOVS, ADDS, DMB, LDR, STRH, LDRB. Only the disabling STR
    // contributes to CODE at the ends of the interval. DATA receives
    // 0x0000008d, 0x008b and 0x8b. Reference values are CRC-16/0x1021
    // on the bytes in input order with the bits reversed in each byte.
    let body = [0x2389, 0x3302, 0xf3bf, 0x8f5f, 0x6814, 0x8093, 0x7915];
    for (ctrl, code, data) in [
        (0, 0x6a89, 0xffff),
        (1, 0x6a89, 0xffff),
        (4, 0xffff, 0x3223),
        (5, 0x6a89, 0x3223),
        (0x15, 0xffff, 0xffff),
    ] {
        let (mut m, _) = board_with(&probe(ctrl, &body));
        m.step_until(GlobalTime::from_nanos(10_000)).unwrap();
        assert_eq!(word(&m, CS), 0);
        assert_eq!(word(&m, CODE), code, "CTRL={ctrl}");
        assert_eq!(word(&m, DATA), data, "CTRL={ctrl}");
        assert_eq!(word(&m, GLOBAL), 0);
        assert_eq!(word(&m, STAT), 0);
        assert_eq!(word(&m, 0x2000_0004), 0x8b);
    }
}

#[test]
fn taken_and_untaken_conditional_branches_split_the_global_sum() {
    // MOVS r3,#0, BNE untaken, ADDS r3,#1, BNE taken, skipped
    // ADDS r3,#2, MOVS r3,#4. Neither BNE is itself signed.
    let body = [0x2300, 0xd100, 0x3301, 0xd100, 0x3302, 0x2304];
    for (ctrl, code, global) in [(0, 0x3a1b, 0), (2, 0x5485, 0x84c7 + 0x1e57)] {
        let (mut m, _) = board_with(&probe(ctrl, &body));
        m.step_until(GlobalTime::from_nanos(10_000)).unwrap();
        assert_eq!(word(&m, CODE), code);
        assert_eq!(word(&m, GLOBAL), global);
    }
}

#[test]
fn signing_pauses_in_a_handler_and_resumes_after_snapshot_restore() {
    let mut vectors = rsemu_dev_secure::st31::rom::synthetic();
    vectors[44..48].copy_from_slice(&0x0010_0181u32.to_le_bytes());
    let mut code = probe(5, &[0xdf00, 0x6814]); // SVC, LDR
    code.resize(0x80, 0);
    // Wait in the handler until the host writes RAM + 4. Neither
    // the handler's loads nor automatic stacking should change DATA.
    for op in [0x6856u16, 0x2e00, 0xd0fc, 0x4770] {
        code.extend(op.to_le_bytes());
    }
    let (mut m, _) = board_with_images(&code, [("st31-rom", vectors)]);
    m.step_until(GlobalTime::from_nanos(15_000)).unwrap();
    assert_eq!(word(&m, CS), 1);
    assert_eq!(word(&m, STAT), 1);
    assert_eq!(word(&m, CODE), 0x437b);
    assert_eq!(word(&m, DATA), 0xffff);
    let saved = m.save().unwrap();
    let mut expected = None;
    for _ in 0..2 {
        m.step_until(GlobalTime::from_nanos(25_000)).unwrap();
        assert_eq!(word(&m, CODE), 0x437b);
        assert_eq!(word(&m, DATA), 0xffff);
        set_word(&m, 0x2000_0004, 1);
        m.step_until(GlobalTime::from_nanos(35_000)).unwrap();
        assert_eq!(word(&m, CS), 0);
        assert_eq!(word(&m, STAT), 1);
        assert_eq!(word(&m, CODE), 0x83cb);
        assert_eq!(word(&m, DATA), 0x03a5);
        let hash = m.state_hash().unwrap();
        assert_eq!(*expected.get_or_insert(hash), hash);
        set_word(&m, CS, 1);
        assert_eq!(word(&m, STAT), 0);
        m.load(&saved).unwrap();
    }
}
