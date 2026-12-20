//! Synthetic Thumb callbacks for the system-area flash driver.

use super::*;

const RECORD: u32 = 0x2000_1100;
const DEST: u32 = 0x0010_0800;
const CALLBACK: u32 = 0x0010_0401;
const FSTAT: u32 = 0x4000_2404;

fn emit(code: &mut Vec<u8>, ops: &[u16], words: &[u32]) {
    code.extend(ops.iter().flat_map(|op| op.to_le_bytes()));
    code.extend(words.iter().flat_map(|word| word.to_le_bytes()));
}

#[test]
fn an_irq_inside_the_callback_preserves_the_call_and_the_pending_program() {
    for misaligned in [false, true] {
        let mut code = Vec::new();
        let adjust = if misaligned { 0xb081 } else { 0xbf00 }; // sub sp,#4 or nop
        emit(
            &mut code,
            &[
                0x4c12, 0x2502, 0x6025, // stop the watchdog
                0x4c12, 0x6025, // enable IRQ1
                0x4b12, 0x4812, 0x4798, // slot 16(callback)
                adjust, 0x4f12, // r7 = RECORD
                0x2444, 0x2666, 0x46b0, 0x46a4, // mark r4, r6, r8 and r12
                0x2000, 0x4910, 0x2222, 0x4b10, 0x4798, // slot 7(0, DEST)
                0x6038, 0x6079, 0x60ba, 0x60fb, 0x613c, 0x617d, 0x61be, // save r0-r6
                0x4641, 0x61f9, 0x4661, 0x6239, // r8 and r12
                0x4669, 0x6279, 0x4671, 0x62b9, // SP and LR
                0x2155, 0x62f9, 0xe7fe, 0, // mark done and park
            ],
            &[
                0x4000_2b08,
                0xe000_e100,
                0x0080_6ed1,
                CALLBACK,
                RECORD,
                DEST,
                0x0080_6ead,
            ],
        );
        code.resize(0x300, 0);
        emit(
            &mut code,
            &[
                0x4909, 0x6308, 0x466a, 0x634a, // save the argument and SP
                0x6b8a, 0x3201, 0x638a, 0x2a01, 0xd102, // count calls, skip IRQ after first
                0x4a06, 0x2302, 0x6013, // pend IRQ1
                0x20aa, 0x4604, 0x4605, 0x4606, 0x4607, 0x4680,
                0x4684, // clobber r0,r4-r8,r12
                0x4770, // bx lr
            ],
            &[RECORD, 0xe000_e200],
        );
        code.resize(0x380, 0);
        emit(
            &mut code,
            &[
                0x4803, 0x2101, 0x63c1, // IRQ1: signal the host
                0x6c01, 0x2900, 0xd0fc, 0x4770, 0, // wait for release and return
            ],
            &[RECORD],
        );
        let mut vectors = rsemu_dev_secure::st31::rom::synthetic();
        vectors[68..72].copy_from_slice(&0x0010_0481u32.to_le_bytes());
        let (mut m, _) = board_with_images(&code, [("st31-rom", vectors.clone())]);
        // Initialize the callback counter and IRQ release flag before their first loads.
        set_word(&m, RECORD + 56, 0);
        set_word(&m, RECORD + 64, 0);
        m.step_until(GlobalTime::from_nanos(50_000)).unwrap();
        assert_eq!(word(&m, FSTAT), 1);
        assert_eq!(word(&m, RECORD + 48), 64);
        assert_eq!(word(&m, RECORD + 52) & 7, 0, "callback stack alignment");
        assert_eq!(word(&m, RECORD + 56), 1);
        assert_eq!(word(&m, RECORD + 60), 1, "IRQ1 entered");
        let snapshot = m.save().unwrap();
        let run = |m: &mut Machine| {
            set_word(m, RECORD + 64, 1);
            m.step_until(GlobalTime::from_nanos(500_000)).unwrap();
            assert_eq!(word(m, RECORD + 44), 0);
            assert!(word(m, RECORD + 56) > 1, "callback repeated");
            m.step_until(GlobalTime::from_nanos(560_000)).unwrap();
            assert_eq!(word(m, FSTAT), 0x41);
            assert_eq!(word(m, DEST), 0);
            let sp = if misaligned { 0x2000_27fc } else { 0x2000_2800 };
            for (i, value) in [
                0,
                DEST,
                0x22,
                0x0080_6ead,
                0x44,
                2,
                0x66,
                0x66,
                0x44,
                sp,
                0x0010_0127,
                0x55,
            ]
            .into_iter()
            .enumerate()
            {
                assert_eq!(word(m, RECORD + i as u32 * 4), value, "word {i}");
            }
            m.state_hash().unwrap()
        };
        let first = run(&mut m);
        // A fresh driver must recover the registered pointer too.
        let (mut m, _) = board_with_images(&code, [("st31-rom", vectors)]);
        m.load(&snapshot).unwrap();
        assert_eq!(run(&mut m), first);
    }
}

fn counting_callback() -> Vec<u8> {
    let mut code = Vec::new();
    emit(
        &mut code,
        &[
            0x4902, 0x6008, // save r0
            0x684a, 0x3201, 0x604a, // increment the call count
            0x4770, // bx lr
        ],
        &[RECORD],
    );
    code
}

#[test]
fn ram_callbacks_run_during_erase_and_invalid_or_cleared_pointers_fall_back_to_polling() {
    const RAM: u32 = 0x2000_1400;
    for ptr in [
        RAM | 1,
        0,
        CALLBACK & !1,
        0x2000_2801,
        0x4000_2405,
        u32::MAX,
    ] {
        let mut code = service_probe(&[
            (16, [CALLBACK, 0, 0]),
            (16, [ptr, 0, 0]),
            (3, [DEST, 0, 0]),
            (22, [0; 3]),
        ]);
        code.resize(0x300, 0);
        code.extend(counting_callback());
        let (mut m, _) = board_with(&code);
        set_word(&m, RECORD + 4, 0); // initialize the callback counter
        for (i, bytes) in counting_callback().as_chunks::<4>().0.iter().enumerate() {
            set_word(&m, RAM + 4 * i as u32, u32::from_le_bytes(*bytes));
        }
        m.step_until(GlobalTime::from_nanos(100_000)).unwrap();
        assert_eq!(word(&m, FSTAT), 1);
        assert_eq!(word(&m, 0x2000_100c), 0);
        if ptr == (RAM | 1) {
            assert_eq!(word(&m, RECORD), 64);
            assert!(word(&m, RECORD + 4) > 1);
        } else {
            assert_eq!(word(&m, RECORD + 4), 0, "pointer {ptr:#x}");
        }
        m.step_until(GlobalTime::from_nanos(1_700_000)).unwrap();
        assert_eq!(word(&m, FSTAT), 0x41);
        assert_eq!(word(&m, 0x2000_1008), 0);
        assert_eq!(word(&m, 0x2000_100c), 112);
    }
}

#[test]
fn a_callback_can_unregister_itself_during_a_busy_program() {
    let mut code = service_probe(&[(16, [CALLBACK, 0, 0]), (7, [0, DEST, 0]), (22, [0; 3])]);
    code.resize(0x300, 0);
    emit(
        &mut code,
        &[
            0x4904, 0x6008, 0x684a, 0x3201, 0x604a, // record argument and count
            0xb510, 0x2000, 0x4b02, 0x4798, 0xbd10, // push, slot 16(0), pop
        ],
        &[RECORD, 0x0080_6ed1],
    );
    let (mut m, _) = board_with(&code);
    set_word(&m, RECORD + 4, 0); // initialize the callback counter
    m.step_until(GlobalTime::from_nanos(550_000)).unwrap();
    assert_eq!(word(&m, RECORD), 64);
    assert_eq!(word(&m, RECORD + 4), 1);
    assert_eq!(word(&m, 0x2000_1008), 112);
}

#[test]
fn only_the_busy_wait_calls_back_while_flash_is_busy_and_the_mask_is_unmet() {
    for (slot, mask) in [(17, 0x40), (18, 0x40), (19, 0x40), (19, 1), (19, 0x20)] {
        let mut code = Vec::new();
        emit(
            &mut code,
            &[0x4c02, 0x6825, 0x066d, 0xd4fc, 0xe002, 0xbf00], // poll until busy
            &[FSTAT],
        );
        code.extend(service_probe(&[
            (16, [CALLBACK, 0, 0]),
            (slot, [mask, 0, 0]),
            (22, [0; 3]),
        ]));
        code.resize(0x300, 0);
        code.extend(counting_callback());
        let (mut m, _) = board_with(&code);
        set_word(&m, RECORD + 4, 0); // initialize the callback counter
        m.step_until(GlobalTime::from_nanos(10_000)).unwrap();
        set_word(&m, FSTAT - 4, 2); // page erase
        set_word(&m, DEST, 0);
        set_word(&m, FSTAT - 4, 0);
        m.step_until(GlobalTime::from_nanos(100_000)).unwrap();
        assert_eq!(word(&m, FSTAT), 1);
        assert_eq!(word(&m, RECORD + 4) > 1, slot == 19 && mask != 1);
        assert_eq!(word(&m, 0x2000_1008) == 112, mask == 1);
        m.step_until(GlobalTime::from_nanos(1_720_000)).unwrap();
        assert_eq!(word(&m, FSTAT), 0x41);
        assert_eq!(word(&m, 0x2000_1008) == 112, mask != 0x20);
        let count = word(&m, RECORD + 4);
        if mask == 0x20 {
            set_word(&m, FSTAT + 0x0c, 0x20); // complete a scan
        }
        m.step_until(GlobalTime::from_nanos(1_820_000)).unwrap();
        assert_eq!(word(&m, 0x2000_1008), 112);
        assert_eq!(word(&m, RECORD + 4), count, "no calls once READY");
    }
}

#[test]
fn a_matching_private_stub_in_supplied_system_flash_still_runs_as_guest_code() {
    let mut sys = rsemu_dev_secure::st31::sysarea::build(1);
    // Jump to a loop indistinguishable from the callback lookup, then
    // leave a marker only if the stand-in erroneously skips that loop.
    sys[0x6e28..0x6e2c].copy_from_slice(&[0x41, 0x20, 0x70, 0x47]); // movs r0,#65, bx lr
    let mut code = service_probe(&[]);
    code.truncate(12);
    emit(
        &mut code,
        &[0x4b02, 0x4798, 0x4902, 0x6008, 0xe7fe, 0],
        &[0x0080_6e25, RECORD],
    );
    let (mut m, _) = board_with_images(&code, [("st31-sys", sys)]);
    m.step_until(GlobalTime::from_nanos(30_000)).unwrap();
    assert_eq!(word(&m, RECORD), 0);
}
