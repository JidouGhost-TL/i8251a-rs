//! Pure Rust, zero-dependency, `no_std`-compatible clean-room model of the **Intel i8251A
//! Programmable Communication Interface (USART)**, **NEC PC-9801 i8253 PIT Channel 2 Baud Rate
//! Generator**, and **PC-98 `INT 19h` Buffered RS-232C BIOS Layer**.
//!
//! # Architecture
//!
//! - [`usart`]: Intel i8251A USART (`0x30` data / `0x32` status & command on PC-98), exact
//!   datasheet Mode/Sync/Command initialization state machine, Status Register flags, modem
//!   handshaking pins, fixed-capacity `no_std` TX/RX ring buffers, and [`connect_null_modem`].
//! - [`pit_baud`]: Intel i8253 PIT Channel 2 baud rate generator (`0x75` counter / `0x77` mode
//!   control on PC-98), supporting 5 MHz (`2,457,600 Hz`) and 8 MHz (`1,996,800 Hz`) base clocks.
//! - [`pc98_serial`]: PC-98 `INT 19h` buffered RS-232C BIOS layer (`AH=00`, `02`, `03`, `04`,
//!   `05`, `06`) and IRQ4 receive-interrupt helper built on top of [`I8251A`] and [`PitBaud`].
//!
//! # Example
//!
//! ```rust
//! use i8251a::{I8251A, PitBaud, PitClock, PIT_MODE_CH2_SQUARE_WAVE};
//!
//! // Program PC-98 PIT Channel 2 for 9600 bps on a 5 MHz-family clock (2.4576 MHz)
//! let mut pit = PitBaud::new(PitClock::Mhz5);
//! pit.write_mode(PIT_MODE_CH2_SQUARE_WAVE);
//! pit.write_counter(0x10); // LSB
//! pit.write_counter(0x00); // MSB
//!
//! // Canonical i8251A software reset (0x00, 0x00, 0x00, 0x40) -> Mode 0x4E (8N1 16x) -> Cmd 0x37
//! let mut usart = I8251A::new();
//! for &b in &[0x00, 0x00, 0x00, 0x40, 0x4E, 0x37] {
//!     usart.write_control(b);
//! }
//!
//! let prescaler = usart.mode().baud_factor().prescaler().unwrap();
//! assert_eq!(pit.baud_rate_bps(prescaler), Some(9_600));
//! ```

#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod pc98_serial;
pub mod pit_baud;
pub mod usart;

pub use pc98_serial::{
    connect_pc98_null_modem, int19_baud_from_code, Int19BufferStatus, Int19InitParams,
    Int19LineStatus, Int19Status, Pc98Serial, DEFAULT_BIOS_RX_CAPACITY, INT19_FN_BUFFER_STATUS,
    INT19_FN_INIT, INT19_FN_LINE_STATUS, INT19_FN_RECEIVE, INT19_FN_RX_IRQ, INT19_FN_SEND,
};
pub use pit_baud::{
    AccessMode, PitBaud, PitClock, PC98_PORT_PIT_CH2, PC98_PORT_PIT_MODE, PIT_CLOCK_5MHZ_HZ,
    PIT_CLOCK_8MHZ_HZ, PIT_MODE_CH2_SQUARE_WAVE,
};
pub use usart::{
    connect_null_modem, BaudFactor, CharLength, CommandInstruction, InitState, ModeInstruction,
    NullModemTransfer, Parity, StopBits, CMD_DTR, CMD_EH, CMD_ER, CMD_IR, CMD_RTS, CMD_RX_EN,
    CMD_SBRK, CMD_TX_EN, DEFAULT_BUFFER_CAPACITY, I8251A, PC98_PORT_CTRL, PC98_PORT_DATA, STAT_DSR,
    STAT_FE, STAT_OE, STAT_PE, STAT_RX_RDY, STAT_SYNDET_BD, STAT_TX_EMPTY, STAT_TX_RDY,
};
