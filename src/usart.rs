//! Intel i8251A Programmable Communication Interface (USART).
//!
//! Models the Intel i8251A datasheet state machine, Mode Instruction, Command Instruction,
//! Status Register, modem handshaking lines (`DSR`, `CTS`, `DTR`, `RTS`, `SBRK`/`BD`),
//! and fixed-capacity `no_std` TX/RX ring buffers.
//!
//! On NEC PC-9801 systems, the onboard RS-232C i8251A is mapped at:
//! - `0x30`: Data read/write (`C/D = 0`)
//! - `0x32`: Status read / Mode & Command write (`C/D = 1`)

/// NEC PC-9801 I/O port for i8251A data read/write (`C/D = 0`).
pub const PC98_PORT_DATA: u16 = 0x30;

/// NEC PC-9801 I/O port for i8251A status read and mode/command write (`C/D = 1`).
pub const PC98_PORT_CTRL: u16 = 0x32;

/// Default TX and RX ring-buffer capacity in bytes.
pub const DEFAULT_BUFFER_CAPACITY: usize = 256;

// --- Command Instruction bits (written to control port in Ready state) ---

/// Command bit 0: Transmit Enable (`TxEN`).
pub const CMD_TX_EN: u8 = 0x01;
/// Command bit 1: Data Terminal Ready (`DTR`).
pub const CMD_DTR: u8 = 0x02;
/// Command bit 2: Receive Enable (`RxE`).
pub const CMD_RX_EN: u8 = 0x04;
/// Command bit 3: Send Break Character (`SBRK`).
pub const CMD_SBRK: u8 = 0x08;
/// Command bit 4: Error Reset (`ER`) — clears `PE`, `OE`, and `FE` status bits.
pub const CMD_ER: u8 = 0x10;
/// Command bit 5: Request To Send (`RTS`).
pub const CMD_RTS: u8 = 0x20;
/// Command bit 6: Internal Reset (`IR`) — returns the USART to Mode Instruction state.
pub const CMD_IR: u8 = 0x40;
/// Command bit 7: Enter Hunt Mode (`EH`, synchronous mode only).
pub const CMD_EH: u8 = 0x80;

// --- Status Register bits (read from control port) ---

/// Status bit 0: Transmitter Ready (`TxRDY`) — TX buffer can accept another byte.
pub const STAT_TX_RDY: u8 = 0x01;
/// Status bit 1: Receiver Ready (`RxRDY`) — at least one unread byte is in the RX buffer.
pub const STAT_RX_RDY: u8 = 0x02;
/// Status bit 2: Transmitter Empty (`TxEMPTY`) — TX buffer has no pending bytes.
pub const STAT_TX_EMPTY: u8 = 0x04;
/// Status bit 3: Parity Error (`PE`).
pub const STAT_PE: u8 = 0x08;
/// Status bit 4: Overrun Error (`OE`).
pub const STAT_OE: u8 = 0x10;
/// Status bit 5: Framing Error (`FE`).
pub const STAT_FE: u8 = 0x20;
/// Status bit 6: Sync Detect (`SYNDET`, sync mode) / Break Detect (`BD`, async mode).
pub const STAT_SYNDET_BD: u8 = 0x40;
/// Status bit 7: Data Set Ready (`DSR`) — reflects external DSR input pin.
pub const STAT_DSR: u8 = 0x80;

/// Fixed-capacity `no_std` FIFO byte ring buffer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ByteRing<const CAP: usize> {
    buf: [u8; CAP],
    head: usize,
    tail: usize,
    len: usize,
}

impl<const CAP: usize> ByteRing<CAP> {
    /// Creates an empty ring buffer.
    pub const fn new() -> Self {
        Self {
            buf: [0; CAP],
            head: 0,
            tail: 0,
            len: 0,
        }
    }

    /// Clears all buffered bytes.
    pub fn clear(&mut self) {
        self.head = 0;
        self.tail = 0;
        self.len = 0;
    }

    /// Returns the number of bytes currently stored.
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns `true` if no bytes are stored.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns `true` if the buffer is completely full.
    pub const fn is_full(&self) -> bool {
        self.len == CAP
    }

    /// Pushes a byte onto the tail. Returns `false` if full.
    pub fn push(&mut self, byte: u8) -> bool {
        if self.is_full() || CAP == 0 {
            return false;
        }
        self.buf[self.tail] = byte;
        self.tail = (self.tail + 1) % CAP;
        self.len += 1;
        true
    }

    /// Pops the oldest byte from the head.
    pub fn pop(&mut self) -> Option<u8> {
        if self.is_empty() || CAP == 0 {
            return None;
        }
        let byte = self.buf[self.head];
        self.head = (self.head + 1) % CAP;
        self.len -= 1;
        Some(byte)
    }
}

/// Control-port initialization state machine of the Intel i8251A.
///
/// After power-on or an Internal Reset (`CMD_IR`), the chip enters [`InitState::ExpectMode`].
/// Writing an asynchronous mode byte moves immediately to [`InitState::Ready`].
/// Writing a synchronous mode byte expects 1 sync character (`SCS = 1`) or 2 sync characters
/// (`SCS = 0`) before entering [`InitState::Ready`].
///
/// Because of this state machine, the canonical datasheet software reset sequence
/// `0x00, 0x00, 0x00, 0x40` guarantees returning to [`InitState::ExpectMode`] from any prior state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitState {
    /// Next control write is interpreted as a Mode Instruction.
    ExpectMode,
    /// Next control write is Sync Character 1 (synchronous mode).
    ExpectSync1,
    /// Next control write is Sync Character 2 (double-character synchronous mode).
    ExpectSync2,
    /// Initialized; subsequent control writes are interpreted as Command Instructions.
    Ready,
}

/// i8251A Mode Instruction bits `B2..B1`: baud rate prescaler or synchronous mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaudFactor {
    /// `0b00`: Synchronous mode.
    Sync,
    /// `0b01`: Asynchronous 1x clock factor.
    X1,
    /// `0b10`: Asynchronous 16x clock factor (standard for PC-98 150–38400 bps).
    X16,
    /// `0b11`: Asynchronous 64x clock factor (used for PC-98 75 bps).
    X64,
}

impl BaudFactor {
    /// Decodes `B2..B1` from a raw Mode Instruction byte.
    pub const fn from_mode_byte(raw: u8) -> Self {
        match raw & 0x03 {
            0b00 => Self::Sync,
            0b01 => Self::X1,
            0b10 => Self::X16,
            _ => Self::X64,
        }
    }

    /// Returns the numeric async prescaler (`1`, `16`, or `64`), or `None` in synchronous mode.
    pub const fn prescaler(self) -> Option<u8> {
        match self {
            Self::Sync => None,
            Self::X1 => Some(1),
            Self::X16 => Some(16),
            Self::X64 => Some(64),
        }
    }
}

/// i8251A Mode Instruction bits `L2..L1`: character data length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CharLength {
    /// `0b00`: 5 data bits.
    Bits5,
    /// `0b01`: 6 data bits.
    Bits6,
    /// `0b10`: 7 data bits.
    Bits7,
    /// `0b11`: 8 data bits.
    Bits8,
}

impl CharLength {
    /// Decodes `L2..L1` from a raw Mode Instruction byte.
    pub const fn from_mode_byte(raw: u8) -> Self {
        match (raw >> 2) & 0x03 {
            0b00 => Self::Bits5,
            0b01 => Self::Bits6,
            0b10 => Self::Bits7,
            _ => Self::Bits8,
        }
    }

    /// Returns the bitmask corresponding to this character length.
    pub const fn mask(self) -> u8 {
        match self {
            Self::Bits5 => 0x1F,
            Self::Bits6 => 0x3F,
            Self::Bits7 => 0x7F,
            Self::Bits8 => 0xFF,
        }
    }

    /// Returns the number of data bits (`5`, `6`, `7`, or `8`).
    pub const fn bits(self) -> u8 {
        match self {
            Self::Bits5 => 5,
            Self::Bits6 => 6,
            Self::Bits7 => 7,
            Self::Bits8 => 8,
        }
    }
}

/// i8251A Mode Instruction parity configuration (`PEN` bit 4, `EP` bit 5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parity {
    /// Parity disabled (`PEN = 0`).
    None,
    /// Odd parity (`PEN = 1, EP = 0`).
    Odd,
    /// Even parity (`PEN = 1, EP = 1`).
    Even,
}

impl Parity {
    /// Decodes `PEN`/`EP` from a raw Mode Instruction byte.
    pub const fn from_mode_byte(raw: u8) -> Self {
        if (raw & 0x10) == 0 {
            Self::None
        } else if (raw & 0x20) == 0 {
            Self::Odd
        } else {
            Self::Even
        }
    }
}

/// i8251A asynchronous Mode Instruction stop-bit selection (`S2..S1`, bits 7..6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopBits {
    /// `0b00`: Invalid per Intel i8251A datasheet.
    Invalid,
    /// `0b01`: 1 stop bit.
    One,
    /// `0b10`: 1.5 stop bits.
    OnePointFive,
    /// `0b11`: 2 stop bits.
    Two,
}

impl StopBits {
    /// Decodes `S2..S1` from a raw async Mode Instruction byte.
    pub const fn from_mode_byte(raw: u8) -> Self {
        match (raw >> 6) & 0x03 {
            0b00 => Self::Invalid,
            0b01 => Self::One,
            0b10 => Self::OnePointFive,
            _ => Self::Two,
        }
    }
}

/// Decoded Intel i8251A Mode Instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModeInstruction {
    raw: u8,
}

impl ModeInstruction {
    /// Creates a decoded Mode Instruction from a raw byte.
    pub const fn from_raw(raw: u8) -> Self {
        Self { raw }
    }

    /// Returns the raw Mode Instruction byte.
    pub const fn raw(self) -> u8 {
        self.raw
    }

    /// Returns the baud rate factor or synchronous mode selection.
    pub const fn baud_factor(self) -> BaudFactor {
        BaudFactor::from_mode_byte(self.raw)
    }

    /// Returns `true` if synchronous mode is selected (`B2..B1 == 0b00`).
    pub const fn is_sync(self) -> bool {
        matches!(self.baud_factor(), BaudFactor::Sync)
    }

    /// Returns the configured character length (5–8 bits).
    pub const fn char_length(self) -> CharLength {
        CharLength::from_mode_byte(self.raw)
    }

    /// Returns the configured parity mode.
    pub const fn parity(self) -> Parity {
        Parity::from_mode_byte(self.raw)
    }

    /// Returns the stop-bit configuration (meaningful in asynchronous mode).
    pub const fn stop_bits(self) -> StopBits {
        StopBits::from_mode_byte(self.raw)
    }

    /// Returns `true` if single-character sync (`SCS`, bit 7) is set in synchronous mode.
    pub const fn single_char_sync(self) -> bool {
        (self.raw & 0x80) != 0
    }

    /// Returns `true` if external sync detect (`ESD`, bit 6) is set in synchronous mode.
    pub const fn external_sync_detect(self) -> bool {
        (self.raw & 0x40) != 0
    }
}

/// Decoded Intel i8251A Command Instruction (excluding transient `ER` and `IR` triggers).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CommandInstruction {
    raw: u8,
}

impl CommandInstruction {
    /// Creates a decoded Command Instruction from a raw byte.
    pub const fn from_raw(raw: u8) -> Self {
        Self { raw }
    }

    /// Returns the raw latched Command Instruction byte.
    pub const fn raw(self) -> u8 {
        self.raw
    }

    /// Bit 0 (`TxEN`): Transmitter enabled.
    pub const fn tx_en(self) -> bool {
        (self.raw & CMD_TX_EN) != 0
    }

    /// Bit 1 (`DTR`): Data Terminal Ready asserted.
    pub const fn dtr(self) -> bool {
        (self.raw & CMD_DTR) != 0
    }

    /// Bit 2 (`RxE`): Receiver enabled.
    pub const fn rx_en(self) -> bool {
        (self.raw & CMD_RX_EN) != 0
    }

    /// Bit 3 (`SBRK`): Send Break Character asserted.
    pub const fn send_break(self) -> bool {
        (self.raw & CMD_SBRK) != 0
    }

    /// Bit 5 (`RTS`): Request To Send asserted.
    pub const fn rts(self) -> bool {
        (self.raw & CMD_RTS) != 0
    }

    /// Bit 7 (`EH`): Enter Hunt Mode (synchronous mode).
    pub const fn hunt_mode(self) -> bool {
        (self.raw & CMD_EH) != 0
    }
}

/// Summary of a bidirectional null-modem exchange via [`connect_null_modem`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NullModemTransfer {
    /// Number of bytes delivered from Peer A to Peer B.
    pub a_to_b: usize,
    /// Number of bytes delivered from Peer B to Peer A.
    pub b_to_a: usize,
    /// Number of bytes dropped at Peer A (RX disabled or RX buffer overrun).
    pub dropped_at_a: usize,
    /// Number of bytes dropped at Peer B (RX disabled or RX buffer overrun).
    pub dropped_at_b: usize,
}

/// Intel i8251A Programmable Communication Interface (USART).
///
/// The const generic `CAP` specifies the fixed capacity of the internal `no_std` TX and RX
/// ring buffers (default [`DEFAULT_BUFFER_CAPACITY`] = 256 bytes).
#[derive(Debug, Clone)]
pub struct I8251A<const CAP: usize = DEFAULT_BUFFER_CAPACITY> {
    init_state: InitState,
    mode: ModeInstruction,
    command: CommandInstruction,
    sync_chars: [u8; 2],
    tx_buf: ByteRing<CAP>,
    rx_buf: ByteRing<CAP>,
    last_rx_byte: u8,
    parity_error: bool,
    overrun_error: bool,
    framing_error: bool,
    syndet_bd: bool,
    dsr_in: bool,
    cts_in: bool,
}

impl I8251A<DEFAULT_BUFFER_CAPACITY> {
    /// Creates a new i8251A USART in power-on reset state with the default 256-byte TX/RX buffers.
    pub const fn new() -> Self {
        Self::with_buffer_capacity()
    }
}

impl Default for I8251A<DEFAULT_BUFFER_CAPACITY> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP: usize> I8251A<CAP> {
    /// Creates a new i8251A USART in power-on reset state with custom const-generic buffer capacity.
    ///
    /// External `CTS` defaults to `true` (clear to send) so single-chip callers without an
    /// attached peer can transmit immediately after asserting `TxEN`. External `DSR` defaults
    /// to `false` until asserted via [`set_dsr`](Self::set_dsr) or [`connect_null_modem`].
    pub const fn with_buffer_capacity() -> Self {
        Self {
            init_state: InitState::ExpectMode,
            mode: ModeInstruction::from_raw(0),
            command: CommandInstruction::from_raw(0),
            sync_chars: [0, 0],
            tx_buf: ByteRing::new(),
            rx_buf: ByteRing::new(),
            last_rx_byte: 0,
            parity_error: false,
            overrun_error: false,
            framing_error: false,
            syndet_bd: false,
            dsr_in: false,
            cts_in: true,
        }
    }

    /// Performs a hardware/internal reset, returning the USART to [`InitState::ExpectMode`].
    pub fn reset(&mut self) {
        self.init_state = InitState::ExpectMode;
        self.command = CommandInstruction::from_raw(0);
        self.tx_buf.clear();
        self.rx_buf.clear();
        self.parity_error = false;
        self.overrun_error = false;
        self.framing_error = false;
        self.syndet_bd = false;
    }

    /// Writes a byte to the control port (`C/D = 1`, PC-98 port `0x32`).
    ///
    /// Interpreted as a Mode Instruction, Sync Character 1/2, or Command Instruction depending
    /// on the current [`InitState`].
    pub fn write_control(&mut self, value: u8) {
        match self.init_state {
            InitState::ExpectMode => {
                self.mode = ModeInstruction::from_raw(value);
                if self.mode.is_sync() {
                    self.init_state = InitState::ExpectSync1;
                } else {
                    self.init_state = InitState::Ready;
                }
            }
            InitState::ExpectSync1 => {
                self.sync_chars[0] = value;
                if self.mode.single_char_sync() {
                    self.init_state = InitState::Ready;
                } else {
                    self.init_state = InitState::ExpectSync2;
                }
            }
            InitState::ExpectSync2 => {
                self.sync_chars[1] = value;
                self.init_state = InitState::Ready;
            }
            InitState::Ready => {
                if (value & CMD_IR) != 0 {
                    self.reset();
                    return;
                }
                if (value & CMD_ER) != 0 {
                    self.parity_error = false;
                    self.overrun_error = false;
                    self.framing_error = false;
                }
                // Latch persistent command bits (exclude transient ER and IR triggers).
                self.command = CommandInstruction::from_raw(value & !(CMD_ER | CMD_IR));
            }
        }
    }

    /// Reads the i8251A Status Register (`C/D = 1`, PC-98 port `0x32`).
    ///
    /// Bit layout:
    /// - Bit 0 (`0x01`): `TxRDY` — TX buffer has room for a byte
    /// - Bit 1 (`0x02`): `RxRDY` — RX buffer has at least one byte ready to read
    /// - Bit 2 (`0x04`): `TxEMPTY` — TX buffer is completely empty
    /// - Bit 3 (`0x08`): `PE` — Parity error
    /// - Bit 4 (`0x10`): `OE` — Overrun error
    /// - Bit 5 (`0x20`): `FE` — Framing error
    /// - Bit 6 (`0x40`): `SYNDET/BD` — Sync detect or break detect
    /// - Bit 7 (`0x80`): `DSR` — Data Set Ready input pin state
    pub fn read_status(&self) -> u8 {
        let mut status = 0u8;
        if !self.tx_buf.is_full() {
            status |= STAT_TX_RDY;
        }
        if !self.rx_buf.is_empty() {
            status |= STAT_RX_RDY;
        }
        if self.tx_buf.is_empty() {
            status |= STAT_TX_EMPTY;
        }
        if self.parity_error {
            status |= STAT_PE;
        }
        if self.overrun_error {
            status |= STAT_OE;
        }
        if self.framing_error {
            status |= STAT_FE;
        }
        if self.syndet_bd {
            status |= STAT_SYNDET_BD;
        }
        if self.dsr_in {
            status |= STAT_DSR;
        }
        status
    }

    /// Writes a byte to the data port (`C/D = 0`, PC-98 port `0x30`).
    ///
    /// The byte is masked to the configured [`CharLength`] and placed into the TX buffer
    /// (if space is available). Outgoing transmission via [`pop_tx_byte`](Self::pop_tx_byte)
    /// requires `TxEN` and `CTS` to be asserted.
    pub fn write_data(&mut self, byte: u8) {
        let masked = byte & self.mode.char_length().mask();
        let _ = self.tx_buf.push(masked);
    }

    /// Reads a byte from the data port (`C/D = 0`, PC-98 port `0x30`).
    ///
    /// Pops the oldest byte from the RX buffer and latches it. If the RX buffer is empty,
    /// returns the previously latched byte (matching real i8251A holding-register behavior).
    pub fn read_data(&mut self) -> u8 {
        if let Some(byte) = self.rx_buf.pop() {
            self.last_rx_byte = byte;
        }
        self.last_rx_byte
    }

    /// Injects an incoming byte from the serial line into the receiver.
    ///
    /// - If `RxE` is not set, the byte is ignored and `false` is returned.
    /// - If the RX buffer is full, `STAT_OE` (overrun error) is latched and `false` is returned.
    /// - Otherwise the byte is masked to [`CharLength`], queued, and `true` is returned.
    pub fn push_rx_byte(&mut self, byte: u8) -> bool {
        self.push_rx_framed(byte, false, false)
    }

    /// Injects an incoming byte along with optional parity and framing error indicators.
    pub fn push_rx_framed(&mut self, byte: u8, parity_error: bool, framing_error: bool) -> bool {
        if !self.command.rx_en() {
            return false;
        }
        if parity_error {
            self.parity_error = true;
        }
        if framing_error {
            self.framing_error = true;
        }
        let masked = byte & self.mode.char_length().mask();
        if !self.rx_buf.push(masked) {
            self.overrun_error = true;
            return false;
        }
        true
    }

    /// Pops the next outgoing byte ready to leave the transmitter.
    ///
    /// Returns `None` if `TxEN` is not set, `CTS` is not asserted, or the TX buffer is empty.
    pub fn pop_tx_byte(&mut self) -> Option<u8> {
        if !self.command.tx_en() || !self.cts_in {
            return None;
        }
        self.tx_buf.pop()
    }

    /// Returns the current control-port initialization state.
    pub const fn init_state(&self) -> InitState {
        self.init_state
    }

    /// Returns the currently latched Mode Instruction.
    pub const fn mode(&self) -> ModeInstruction {
        self.mode
    }

    /// Returns the currently latched Command Instruction.
    pub const fn command(&self) -> CommandInstruction {
        self.command
    }

    /// Returns the two synchronous-mode sync characters.
    pub const fn sync_chars(&self) -> [u8; 2] {
        self.sync_chars
    }

    /// Returns the number of bytes currently queued in the TX buffer.
    pub const fn tx_len(&self) -> usize {
        self.tx_buf.len()
    }

    /// Returns the number of bytes currently queued in the RX buffer.
    pub const fn rx_len(&self) -> usize {
        self.rx_buf.len()
    }

    /// Returns the capacity of each internal ring buffer.
    pub const fn buffer_capacity(&self) -> usize {
        CAP
    }

    /// Returns `true` if `TxEN` is set.
    pub const fn tx_enabled(&self) -> bool {
        self.command.tx_en()
    }

    /// Returns `true` if `RxE` is set.
    pub const fn rx_enabled(&self) -> bool {
        self.command.rx_en()
    }

    /// Returns the state of the `DTR` output pin.
    pub const fn dtr(&self) -> bool {
        self.command.dtr()
    }

    /// Returns the state of the `RTS` output pin.
    pub const fn rts(&self) -> bool {
        self.command.rts()
    }

    /// Returns `true` if `SBRK` (Send Break) is currently asserted.
    pub const fn send_break(&self) -> bool {
        self.command.send_break()
    }

    /// Returns the hardware `TxRDY` output pin state (gated by `TxEN`, `CTS`, and TX buffer space).
    pub const fn tx_rdy_pin(&self) -> bool {
        self.command.tx_en() && self.cts_in && !self.tx_buf.is_full()
    }

    /// Returns the hardware `RxRDY` output pin state (true when at least one byte is in RX buffer).
    pub const fn rx_rdy_pin(&self) -> bool {
        !self.rx_buf.is_empty()
    }

    /// Sets the external `DSR` (Data Set Ready) input pin state.
    pub fn set_dsr(&mut self, active: bool) {
        self.dsr_in = active;
    }

    /// Returns the current `DSR` input pin state.
    pub const fn dsr(&self) -> bool {
        self.dsr_in
    }

    /// Sets the external `CTS` (Clear To Send) input pin state.
    pub fn set_cts(&mut self, active: bool) {
        self.cts_in = active;
    }

    /// Returns the current `CTS` input pin state.
    pub const fn cts(&self) -> bool {
        self.cts_in
    }

    /// Sets the `SYNDET` / `BD` (Break Detect) status flag.
    pub fn set_break_detect(&mut self, active: bool) {
        self.syndet_bd = active;
    }
}

/// Connects two i8251A peers across a deterministic virtual null-modem cable.
///
/// Performs one bidirectional transfer cycle:
/// 1. Cross-wires modem handshaking lines:
///    - `peer_a.DSR <- peer_b.DTR`, `peer_b.DSR <- peer_a.DTR`
///    - `peer_a.CTS <- peer_b.RTS`, `peer_b.CTS <- peer_a.RTS`
///    - `peer_a.BD  <- peer_b.SBRK`, `peer_b.BD  <- peer_a.SBRK`
/// 2. Drains all ready TX bytes from `peer_a` into `peer_b` and from `peer_b` into `peer_a`.
///    If the two peers have mismatched framing (character length, parity, or stop bits),
///    the receiver latches `STAT_FE` (framing error) on delivered bytes.
pub fn connect_null_modem<const A: usize, const B: usize>(
    peer_a: &mut I8251A<A>,
    peer_b: &mut I8251A<B>,
) -> NullModemTransfer {
    peer_a.set_dsr(peer_b.dtr());
    peer_b.set_dsr(peer_a.dtr());

    peer_a.set_cts(peer_b.rts());
    peer_b.set_cts(peer_a.rts());

    peer_a.set_break_detect(peer_b.send_break());
    peer_b.set_break_detect(peer_a.send_break());

    let framing_mismatch = peer_a.mode().char_length() != peer_b.mode().char_length()
        || peer_a.mode().parity() != peer_b.mode().parity()
        || peer_a.mode().stop_bits() != peer_b.mode().stop_bits();

    let mut transfer = NullModemTransfer::default();

    while let Some(byte) = peer_a.pop_tx_byte() {
        if peer_b.push_rx_framed(byte, false, framing_mismatch) {
            transfer.a_to_b += 1;
        } else {
            transfer.dropped_at_b += 1;
        }
    }

    while let Some(byte) = peer_b.pop_tx_byte() {
        if peer_a.push_rx_framed(byte, false, framing_mismatch) {
            transfer.b_to_a += 1;
        } else {
            transfer.dropped_at_a += 1;
        }
    }

    transfer
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canonical_software_reset_works_from_every_state() {
        let initial_states = [
            // Fresh power-on (ExpectMode)
            &[][..],
            // Sync mode awaiting sync char 1 (ExpectSync1)
            &[0x00][..],
            // Sync mode awaiting sync char 2 (ExpectSync2)
            &[0x00, 0x16][..],
            // Fully initialized Ready state
            &[0x4E, 0x37][..],
        ];

        for prefix in initial_states {
            let mut usart = I8251A::new();
            for &b in prefix {
                usart.write_control(b);
            }
            // Canonical Intel i8251A software reset sequence: 0x00, 0x00, 0x00, 0x40
            for &b in &[0x00, 0x00, 0x00, CMD_IR] {
                usart.write_control(b);
            }
            assert_eq!(usart.init_state(), InitState::ExpectMode);

            // Configure 8N1 16x (0x4E) and enable TX/RX/DTR/RTS + ER (0x37)
            usart.write_control(0x4E);
            assert_eq!(usart.init_state(), InitState::Ready);
            assert_eq!(usart.mode().baud_factor(), BaudFactor::X16);
            assert_eq!(usart.mode().char_length(), CharLength::Bits8);
            assert_eq!(usart.mode().parity(), Parity::None);
            assert_eq!(usart.mode().stop_bits(), StopBits::One);

            usart.write_control(0x37);
            assert!(usart.tx_enabled());
            assert!(usart.rx_enabled());
            assert!(usart.dtr());
            assert!(usart.rts());
        }
    }

    #[test]
    fn overrun_error_and_error_reset() {
        let mut usart = I8251A::<2>::with_buffer_capacity();
        usart.write_control(0x4E);
        usart.write_control(CMD_RX_EN);

        assert!(usart.push_rx_byte(0xAA));
        assert!(usart.push_rx_byte(0xBB));
        assert_eq!(usart.read_status() & STAT_OE, 0);

        // Third byte overflows the 2-byte RX ring and latches OE
        assert!(!usart.push_rx_byte(0xCC));
        assert_ne!(usart.read_status() & STAT_OE, 0);
        assert_ne!(usart.read_status() & STAT_RX_RDY, 0);

        // Error Reset (CMD_ER) clears OE without dropping buffered RX bytes
        usart.write_control(CMD_RX_EN | CMD_ER);
        assert_eq!(usart.read_status() & STAT_OE, 0);
        assert_eq!(usart.read_data(), 0xAA);
        assert_eq!(usart.read_data(), 0xBB);
        assert_eq!(usart.read_status() & STAT_RX_RDY, 0);
    }

    #[test]
    fn char_length_masking() {
        let mut usart = I8251A::new();
        // 7-bit, even parity, 1 stop bit, 16x: 0b01_11_10_10 = 0x7A
        usart.write_control(0x7A);
        usart.write_control(CMD_TX_EN | CMD_RX_EN);
        assert_eq!(usart.mode().char_length(), CharLength::Bits7);
        assert_eq!(usart.mode().parity(), Parity::Even);

        usart.write_data(0xFF);
        assert_eq!(usart.pop_tx_byte(), Some(0x7F));
        assert!(usart.push_rx_byte(0xC1));
        assert_eq!(usart.read_data(), 0x41);
    }
}
