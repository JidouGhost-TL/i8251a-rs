# i8251a

**Pure Rust, zero-dependency, `no_std`-compatible clean-room model of the Intel i8251A USART, PC-98 i8253 PIT Channel 2 baud rate generator, and PC-98 `INT 19h` buffered RS-232C layer.**

[![License](https://img.shields.io/badge/license-MIT%2FApache--2.0-blue.svg)](#license)
[![no_std](https://img.shields.io/badge/no__std-compatible-success.svg)](#features)

`i8251a` implements the **Intel i8251A Programmable Communication Interface (USART)** (`0x30`/`0x32` on NEC PC-9801), the **Intel i8253 PIT Channel 2** baud rate generator (`0x75`/`0x77` on PC-9801), and the **PC-98 `INT 19h` buffered RS-232C BIOS layer** (`AH=00`, `02`, `03`, `04`, `05`, `06`) with deterministic 2-peer null-modem exchange.

---

## Features

- **Zero dependencies**: `[dependencies]` is empty.
- **`#![no_std]`**: `default = ["std"]`, `std = ["alloc"]`, `alloc = []`; all components use fixed-capacity `no_std` ring buffers with no allocator required.
- **`#![forbid(unsafe_code)]`** and **`#![warn(missing_docs)]`**.
- **Intel i8251A USART (`usart`)**: Exact datasheet reset/init state machine (`ExpectMode` -> `ExpectSync1`/`ExpectSync2` -> `Ready`), Mode Instruction (`1x`/`16x`/`64x`/sync, 5–8 bit character length, none/odd/even parity, 1/1.5/2 stop bits), Command Instruction (`TxEN`, `DTR`, `RxE`, `SBRK`, `ER`, `RTS`, `IR`, `EH`), Status Register (`TxRDY`, `RxRDY`, `TxEMPTY`, `PE`, `OE`, `FE`, `SYNDET/BD`, `DSR`), and `connect_null_modem` for deterministic 2-peer loopback.
- **PC-98 i8253 PIT Channel 2 Baud Generator (`pit_baud`)**: Supports both PC-98 5 MHz-family (`2,457,600 Hz`) and 8 MHz-family (`1,996,800 Hz`) PIT base clocks, `0xB6` square-wave mode + 16-bit LE divisor, counter latch readback, and exact `baud_rate_bps` / `divisor_for_baud` conversion.
- **PC-98 `INT 19h` Buffered RS-232C Layer (`pc98_serial`)**: Models `AH=00` (init), `AH=02` (IRQ4 RX interrupt control), `AH=03` (send), `AH=04` (receive), `AH=05` (buffer status), and `AH=06` (line/modem/IRQ4 status).

---

## Quickstart

```rust
use i8251a::{connect_null_modem, I8251A, PitBaud, PitClock, PIT_MODE_CH2_SQUARE_WAVE};

// Program PC-98 PIT Channel 2 for 9600 bps on a 5 MHz-family clock (2.4576 MHz)
let mut pit = PitBaud::new(PitClock::Mhz5);
pit.write_mode(PIT_MODE_CH2_SQUARE_WAVE);
pit.write_counter(0x10);
pit.write_counter(0x00);

// Canonical i8251A reset (0x00, 0x00, 0x00, 0x40) -> Mode 0x4E (8N1 16x) -> Command 0x37
let mut a = I8251A::new();
let mut b = I8251A::new();
for peer in [&mut a, &mut b] {
    for &byte in &[0x00, 0x00, 0x00, 0x40, 0x4E, 0x37] {
        peer.write_control(byte);
    }
}
assert_eq!(pit.baud_rate_bps(a.mode().baud_factor().prescaler().unwrap()), Some(9_600));

// Deterministic 2-peer null-modem exchange
a.write_data(0x5A);
let xfer = connect_null_modem(&mut a, &mut b);
assert_eq!(xfer.a_to_b, 1);
assert_eq!(b.read_data(), 0x5A);
```

---

## Accuracy, honestly

| Part | Status | Source |
| --- | --- | --- |
| i8251A reset/init state machine (`0x00, 0x00, 0x00, 0x40` -> Mode -> Sync1/Sync2 -> Command) | **datasheet-exact** | Intel i8251A Programmable Communication Interface Datasheet |
| Mode Instruction (`B2..B1`, `L2..L1`, `PEN`, `EP`, `S2..S1`, `SCS`, `ESD`) & character bitmasking | **datasheet-exact** | Intel i8251A Datasheet |
| Command Instruction (`TxEN`, `DTR`, `RxE`, `SBRK`, `ER`, `RTS`, `IR`, `EH`) & Status Register (`TxRDY`, `RxRDY`, `TxEMPTY`, `PE`, `OE`, `FE`, `SYNDET/BD`, `DSR`) | **datasheet-exact** | Intel i8251A Datasheet |
| PIT Channel 2 (`0x75`/`0x77`) mode `0xB6`, 16-bit LE divisor (`0x0000` = `65,536`), 5 MHz (`2,457,600 Hz`) & 8 MHz (`1,996,800 Hz`) baud calculation | **datasheet-exact** | Intel i8253/8254 Datasheet; NEC PC-9801 Technical Reference |
| TX/RX shift-register bit timing | **byte-atomic** | Fixed-capacity `no_std` ring buffers transfer whole framed bytes immediately on `connect_null_modem` / `pop_tx_byte` rather than simulating per-bit serial waveforms |
| Synchronous mode hunt/sync detection (`EH` / `SYNDET`) | **state-modelled** | Mode/sync character state machine and `EH` command latch are modelled; bit-level synchronous framing is not simulated |
| PC-98 `INT 19h` (`AH=00`, `02`, `03`, `04`, `05`, `06`) & IRQ4 RX ring | **modelled** | NEC PC-9801 BIOS RS-232C specification; hardware-level XON/XOFF auto-throttling is stored as parameters for host integration |

Nothing here was measured on real Intel or NEC silicon. Clean-room implementation derived solely from public hardware datasheets and technical references.

---

## License

Licensed under either of:
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))
