//! NEC PC-9801 `INT 19h` Buffered RS-232C BIOS Layer & IRQ4 Helper.
//!
//! Models the standard PC-9801 RS-232C BIOS services (`INT 19h`) layered directly on top of
//! [`I8251A`] and [`PitBaud`], together with a fixed-capacity `no_std` software receive ring
//! buffer and IRQ4 (`INT 0Ch`) interrupt-service helper:
//!
//! - `AH = 0x00`: [`Pc98Serial::int19_init`] — Program PIT Ch2 baud rate, reset & initialize i8251A, clear RX buffer
//! - `AH = 0x02`: [`Pc98Serial::int19_set_rx_irq`] — Enable/disable IRQ4 receive buffering
//! - `AH = 0x03`: [`Pc98Serial::int19_send`] — Transmit one byte
//! - `AH = 0x04`: [`Pc98Serial::int19_receive`] — Receive one byte from the BIOS buffer (or USART)
//! - `AH = 0x05`: [`Pc98Serial::int19_buffer_status`] — Query RX buffered byte count, overflow, and TX readiness
//! - `AH = 0x06`: [`Pc98Serial::int19_line_status`] — Query i8251A status register and modem/IRQ4 line state

use crate::pit_baud::{PitBaud, PitClock, PIT_MODE_CH2_SQUARE_WAVE};
use crate::usart::{
    connect_null_modem as connect_usart_null_modem, ByteRing, NullModemTransfer, CMD_IR,
    DEFAULT_BUFFER_CAPACITY, I8251A, STAT_TX_RDY,
};

/// PC-98 `INT 19h` function code: Initialize RS-232C port.
pub const INT19_FN_INIT: u8 = 0x00;
/// PC-98 `INT 19h` function code: Control receive interrupt (IRQ4).
pub const INT19_FN_RX_IRQ: u8 = 0x02;
/// PC-98 `INT 19h` function code: Send character.
pub const INT19_FN_SEND: u8 = 0x03;
/// PC-98 `INT 19h` function code: Receive character.
pub const INT19_FN_RECEIVE: u8 = 0x04;
/// PC-98 `INT 19h` function code: Get send/receive buffer status.
pub const INT19_FN_BUFFER_STATUS: u8 = 0x05;
/// PC-98 `INT 19h` function code: Get line/USART status.
pub const INT19_FN_LINE_STATUS: u8 = 0x06;

/// Default BIOS `INT 19h` software receive ring buffer capacity in bytes.
pub const DEFAULT_BIOS_RX_CAPACITY: usize = 256;

/// Standard PC-98 `INT 19h AH=00` baud rate table (`AL` code -> bps).
///
/// Code `0` (75 bps) uses the 64x i8251A prescaler; codes `1..=9` use the 16x prescaler.
pub const fn int19_baud_from_code(al_code: u8) -> Option<u32> {
    match al_code {
        0 => Some(75),
        1 => Some(150),
        2 => Some(300),
        3 => Some(600),
        4 => Some(1_200),
        5 => Some(2_400),
        6 => Some(4_800),
        7 => Some(9_600),
        8 => Some(19_200),
        9 => Some(38_400),
        _ => None,
    }
}

/// Parameters for `INT 19h AH=00` (Initialize RS-232C).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Int19InitParams {
    /// `AL`: PC-98 BIOS baud rate code (`0` = 75 bps .. `7` = 9600 bps .. `9` = 38400 bps).
    pub baud_code: u8,
    /// `CH`: i8251A Mode Instruction byte (e.g., `0x4E` for 8N1 16x).
    pub mode: u8,
    /// `CL`: i8251A Command Instruction byte (e.g., `0x37` for RTS|ER|RxE|DTR|TxEN).
    pub command: u8,
    /// `BH`: XON flow-control character (typically `0x11`).
    pub xon_char: u8,
    /// `BL`: XOFF flow-control character (typically `0x13`).
    pub xoff_char: u8,
    /// `DX`: Requested software RX buffer size (clamped to `RX_BUF`; `0` uses full capacity).
    pub rx_buffer_limit: usize,
}

impl Int19InitParams {
    /// Creates standard 8N1 (`0x4E` mode, `0x37` command) parameters for a BIOS baud code.
    pub const fn standard_8n1(baud_code: u8) -> Self {
        Self {
            baud_code,
            mode: 0x4E,
            command: 0x37,
            xon_char: 0x11,
            xoff_char: 0x13,
            rx_buffer_limit: 0,
        }
    }
}

/// Result status returned by `INT 19h` operations (analogous to BIOS `AH` return code).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Int19Status {
    /// `0x00`: Operation completed without error.
    Ok,
    /// `0x01`: Invalid parameter (e.g., unsupported baud code or zero prescaler).
    InvalidParam,
    /// `0x02`: No byte available in the receive buffer.
    NoData,
    /// `0x03`: Transmitter not enabled or TX buffer full (`TxRDY` deasserted).
    TxNotReady,
}

impl Int19Status {
    /// Returns the numeric BIOS-style status code.
    pub const fn code(self) -> u8 {
        match self {
            Self::Ok => 0x00,
            Self::InvalidParam => 0x01,
            Self::NoData => 0x02,
            Self::TxNotReady => 0x03,
        }
    }
}

/// Send/receive buffer status returned by `INT 19h AH=05`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Int19BufferStatus {
    /// Number of bytes currently queued in the BIOS RX ring buffer (or hardware RX FIFO if IRQ4 is off).
    pub rx_buffered: usize,
    /// Effective BIOS RX buffer capacity in bytes.
    pub rx_capacity: usize,
    /// Whether the BIOS RX ring buffer overflowed since the last `AH=00` init.
    pub rx_overflow: bool,
    /// Whether the i8251A transmitter is ready to accept another byte.
    pub tx_ready: bool,
    /// Raw i8251A Status Register value.
    pub usart_status: u8,
}

/// Line and interrupt status returned by `INT 19h AH=06`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Int19LineStatus {
    /// Raw i8251A Status Register value (`read_status()`).
    pub usart_status: u8,
    /// External `DSR` input pin state.
    pub dsr: bool,
    /// External `CTS` input pin state.
    pub cts: bool,
    /// `DTR` output pin state.
    pub dtr: bool,
    /// `RTS` output pin state.
    pub rts: bool,
    /// Whether IRQ4 receive buffering is currently enabled.
    pub irq4_enabled: bool,
    /// Whether IRQ4 is currently pending (enabled and hardware `RxRDY` is asserted).
    pub irq4_pending: bool,
}

/// Integrated PC-98 RS-232C controller combining [`I8251A`], [`PitBaud`], and `INT 19h` buffering.
#[derive(Debug, Clone)]
pub struct Pc98Serial<
    const HW_CAP: usize = DEFAULT_BUFFER_CAPACITY,
    const RX_BUF: usize = DEFAULT_BIOS_RX_CAPACITY,
> {
    usart: I8251A<HW_CAP>,
    pit: PitBaud,
    bios_rx: ByteRing<RX_BUF>,
    rx_limit: usize,
    rx_overflow: bool,
    irq4_enabled: bool,
    xon_char: u8,
    xoff_char: u8,
}

impl Pc98Serial<DEFAULT_BUFFER_CAPACITY, DEFAULT_BIOS_RX_CAPACITY> {
    /// Creates a new PC-98 serial subsystem with the given [`PitClock`] and default 256-byte buffers.
    pub const fn new(clock: PitClock) -> Self {
        Self::with_buffer_capacities(clock)
    }
}

impl Default for Pc98Serial<DEFAULT_BUFFER_CAPACITY, DEFAULT_BIOS_RX_CAPACITY> {
    fn default() -> Self {
        Self::new(PitClock::Mhz5)
    }
}

impl<const HW_CAP: usize, const RX_BUF: usize> Pc98Serial<HW_CAP, RX_BUF> {
    /// Creates a new PC-98 serial subsystem with custom const-generic hardware and BIOS buffer sizes.
    pub const fn with_buffer_capacities(clock: PitClock) -> Self {
        Self {
            usart: I8251A::with_buffer_capacity(),
            pit: PitBaud::new(clock),
            bios_rx: ByteRing::new(),
            rx_limit: RX_BUF,
            rx_overflow: false,
            irq4_enabled: false,
            xon_char: 0x11,
            xoff_char: 0x13,
        }
    }

    /// Returns a shared reference to the underlying [`I8251A`] USART.
    pub const fn usart(&self) -> &I8251A<HW_CAP> {
        &self.usart
    }

    /// Returns a mutable reference to the underlying [`I8251A`] USART.
    pub fn usart_mut(&mut self) -> &mut I8251A<HW_CAP> {
        &mut self.usart
    }

    /// Returns a shared reference to the underlying [`PitBaud`] generator.
    pub const fn pit(&self) -> &PitBaud {
        &self.pit
    }

    /// Returns a mutable reference to the underlying [`PitBaud`] generator.
    pub fn pit_mut(&mut self) -> &mut PitBaud {
        &mut self.pit
    }

    /// Returns the configured XON/XOFF characters `(xon, xoff)`.
    pub const fn flow_chars(&self) -> (u8, u8) {
        (self.xon_char, self.xoff_char)
    }

    /// Returns `true` if IRQ4 receive buffering is enabled.
    pub const fn irq4_enabled(&self) -> bool {
        self.irq4_enabled
    }

    /// Returns `true` if IRQ4 is currently pending (enabled and hardware `RxRDY` is asserted).
    pub const fn irq4_pending(&self) -> bool {
        self.irq4_enabled && self.usart.rx_rdy_pin()
    }

    /// Returns the currently effective baud rate in bps, combining PIT Ch2 and the i8251A prescaler.
    pub fn baud_rate_bps(&self) -> Option<u32> {
        let prescaler = self.usart.mode().baud_factor().prescaler()?;
        self.pit.baud_rate_bps(prescaler)
    }

    /// Runs the IRQ4 (`INT 0Ch`) receive interrupt handler, draining available bytes from the
    /// i8251A hardware RX FIFO into the BIOS `INT 19h` software ring buffer.
    ///
    /// Does nothing and returns `0` if IRQ4 is disabled. Returns the number of bytes moved.
    pub fn service_irq4(&mut self) -> usize {
        if !self.irq4_enabled {
            return 0;
        }
        let mut moved = 0usize;
        while self.usart.rx_rdy_pin() {
            let byte = self.usart.read_data();
            if self.bios_rx.len() < self.rx_limit && self.bios_rx.push(byte) {
                moved += 1;
            } else {
                self.rx_overflow = true;
            }
        }
        moved
    }

    /// `INT 19h AH=00`: Initializes PIT Channel 2 and the i8251A USART, resets the BIOS RX ring.
    pub fn int19_init(&mut self, params: Int19InitParams) -> Int19Status {
        let Some(baud_bps) = int19_baud_from_code(params.baud_code) else {
            return Int19Status::InvalidParam;
        };

        // Run canonical i8251A software reset sequence: 0x00, 0x00, 0x00, 0x40
        for &b in &[0x00, 0x00, 0x00, CMD_IR] {
            self.usart.write_control(b);
        }
        self.usart.write_control(params.mode);
        let Some(prescaler) = self.usart.mode().baud_factor().prescaler() else {
            return Int19Status::InvalidParam;
        };

        let Some(divisor) = PitBaud::divisor_for_baud(self.pit.clock(), baud_bps, prescaler) else {
            return Int19Status::InvalidParam;
        };

        self.pit.write_mode(PIT_MODE_CH2_SQUARE_WAVE);
        let [lsb, msb] = divisor.to_le_bytes();
        self.pit.write_counter(lsb);
        self.pit.write_counter(msb);

        self.usart.write_control(params.command);

        self.bios_rx.clear();
        self.rx_limit = if params.rx_buffer_limit == 0 || params.rx_buffer_limit > RX_BUF {
            RX_BUF
        } else {
            params.rx_buffer_limit
        };
        self.rx_overflow = false;
        self.irq4_enabled = false;
        self.xon_char = params.xon_char;
        self.xoff_char = params.xoff_char;

        Int19Status::Ok
    }

    /// `INT 19h AH=02`: Enables or disables IRQ4 receive interrupt buffering.
    ///
    /// When enabling IRQ4, any bytes already waiting in the hardware RX FIFO are immediately
    /// serviced into the BIOS ring buffer.
    pub fn int19_set_rx_irq(&mut self, enable: bool) -> Int19Status {
        self.irq4_enabled = enable;
        if enable {
            let _ = self.service_irq4();
        }
        Int19Status::Ok
    }

    /// `INT 19h AH=03`: Transmits a single byte via the i8251A USART.
    pub fn int19_send(&mut self, byte: u8) -> Int19Status {
        let status = self.usart.read_status();
        if !self.usart.tx_enabled() || (status & STAT_TX_RDY) == 0 {
            return Int19Status::TxNotReady;
        }
        self.usart.write_data(byte);
        Int19Status::Ok
    }

    /// `INT 19h AH=04`: Receives a single byte.
    ///
    /// When IRQ4 is enabled, drains pending hardware bytes via [`service_irq4`](Self::service_irq4)
    /// and pops from the BIOS software RX ring buffer. When IRQ4 is disabled, pops directly from
    /// the i8251A hardware RX buffer if `RxRDY` is set.
    pub fn int19_receive(&mut self) -> Result<u8, Int19Status> {
        if self.irq4_enabled {
            let _ = self.service_irq4();
            self.bios_rx.pop().ok_or(Int19Status::NoData)
        } else if self.usart.rx_rdy_pin() {
            Ok(self.usart.read_data())
        } else {
            Err(Int19Status::NoData)
        }
    }

    /// `INT 19h AH=05`: Returns send/receive buffer status.
    pub fn int19_buffer_status(&mut self) -> Int19BufferStatus {
        if self.irq4_enabled {
            let _ = self.service_irq4();
        }
        let usart_status = self.usart.read_status();
        let rx_buffered = if self.irq4_enabled {
            self.bios_rx.len()
        } else {
            self.usart.rx_len()
        };
        Int19BufferStatus {
            rx_buffered,
            rx_capacity: self.rx_limit,
            rx_overflow: self.rx_overflow,
            tx_ready: self.usart.tx_enabled() && (usart_status & STAT_TX_RDY) != 0,
            usart_status,
        }
    }

    /// `INT 19h AH=06`: Returns current i8251A line status, modem pins, and IRQ4 state.
    pub fn int19_line_status(&self) -> Int19LineStatus {
        Int19LineStatus {
            usart_status: self.usart.read_status(),
            dsr: self.usart.dsr(),
            cts: self.usart.cts(),
            dtr: self.usart.dtr(),
            rts: self.usart.rts(),
            irq4_enabled: self.irq4_enabled,
            irq4_pending: self.irq4_pending(),
        }
    }
}

/// Connects two [`Pc98Serial`] peers across a virtual null-modem cable and services IRQ4 on
/// both sides if enabled.
pub fn connect_pc98_null_modem<
    const HA: usize,
    const RA: usize,
    const HB: usize,
    const RB: usize,
>(
    peer_a: &mut Pc98Serial<HA, RA>,
    peer_b: &mut Pc98Serial<HB, RB>,
) -> NullModemTransfer {
    let transfer = connect_usart_null_modem(peer_a.usart_mut(), peer_b.usart_mut());
    let _ = peer_a.service_irq4();
    let _ = peer_b.service_irq4();
    transfer
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn int19_init_9600_bps_5mhz_and_8mhz() {
        let mut s5 = Pc98Serial::new(PitClock::Mhz5);
        assert_eq!(
            s5.int19_init(Int19InitParams::standard_8n1(7)),
            Int19Status::Ok
        );
        assert_eq!(s5.pit().divisor(), Some(0x0010));
        assert_eq!(s5.baud_rate_bps(), Some(9_600));

        let mut s8 = Pc98Serial::new(PitClock::Mhz8);
        assert_eq!(
            s8.int19_init(Int19InitParams::standard_8n1(7)),
            Int19Status::Ok
        );
        assert_eq!(s8.pit().divisor(), Some(0x000D));
        assert_eq!(s8.baud_rate_bps(), Some(9_600));
    }

    #[test]
    fn int19_invalid_baud_code_rejected() {
        let mut serial = Pc98Serial::new(PitClock::Mhz5);
        assert_eq!(
            serial.int19_init(Int19InitParams::standard_8n1(99)),
            Int19Status::InvalidParam
        );
    }

    #[test]
    fn int19_irq4_buffered_receive_and_overflow() {
        let mut serial = Pc98Serial::<16, 4>::with_buffer_capacities(PitClock::Mhz5);
        assert_eq!(
            serial.int19_init(Int19InitParams::standard_8n1(7)),
            Int19Status::Ok
        );
        assert_eq!(serial.int19_set_rx_irq(true), Int19Status::Ok);

        for b in [0x10u8, 0x20, 0x30, 0x40, 0x50] {
            assert!(serial.usart_mut().push_rx_byte(b));
        }
        assert!(serial.irq4_pending());

        let status = serial.int19_buffer_status();
        assert_eq!(status.rx_buffered, 4);
        assert_eq!(status.rx_capacity, 4);
        assert!(status.rx_overflow);

        assert_eq!(serial.int19_receive(), Ok(0x10));
        assert_eq!(serial.int19_receive(), Ok(0x20));
        assert_eq!(serial.int19_receive(), Ok(0x30));
        assert_eq!(serial.int19_receive(), Ok(0x40));
        assert_eq!(serial.int19_receive(), Err(Int19Status::NoData));
    }
}
