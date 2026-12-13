//! NEC PC-9801 Intel i8253 PIT Channel 2 Baud Rate Generator.
//!
//! On PC-9801 machines, Channel 2 of the Intel i8253/i8254 Programmable Interval Timer
//! generates the `TxC`/`RxC` clock fed into the onboard i8251A USART:
//! - Port `0x75`: PIT Channel 2 counter read/write
//! - Port `0x77`: PIT mode/command register write
//!
//! The PIT input clock depends on the PC-98 system clock family:
//! - 5 MHz family (5 / 10 / 20 MHz, etc.): `2,457,600 Hz`
//! - 8 MHz family (8 / 16 MHz, etc.): `1,996,800 Hz`
//!
//! For example, writing mode `0xB6` (Channel 2, LSB+MSB, Mode 3 Square Wave, Binary) and
//! 16-bit little-endian divisor `0x0010` (16) on a `2,457,600 Hz` PIT clock with an i8251A
//! 16x prescaler produces `2,457,600 / (16 * 16) = 9,600 bps`.

/// NEC PC-9801 I/O port for i8253 PIT Channel 2 counter data.
pub const PC98_PORT_PIT_CH2: u16 = 0x75;

/// NEC PC-9801 I/O port for i8253 PIT mode/command control register.
pub const PC98_PORT_PIT_MODE: u16 = 0x77;

/// Standard PC-98 PIT input frequency for 5 MHz-family systems (`2,457,600 Hz`).
pub const PIT_CLOCK_5MHZ_HZ: u32 = 2_457_600;

/// Standard PC-98 PIT input frequency for 8 MHz-family systems (`1,996,800 Hz`).
pub const PIT_CLOCK_8MHZ_HZ: u32 = 1_996_800;

/// Canonical i8253 control word for Channel 2 baud generation:
/// Channel 2 (`0b10`), LSB then MSB (`0b11`), Mode 3 Square Wave (`0b011`), Binary (`0`).
pub const PIT_MODE_CH2_SQUARE_WAVE: u8 = 0xB6;

/// PC-98 PIT base input clock selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PitClock {
    /// 5 MHz-family PC-98 PIT clock (`2,457,600 Hz`).
    Mhz5,
    /// 8 MHz-family PC-98 PIT clock (`1,996,800 Hz`).
    Mhz8,
    /// Custom PIT input frequency in Hz.
    Custom(u32),
}

impl PitClock {
    /// Returns the PIT input clock frequency in Hz.
    pub const fn hz(self) -> u32 {
        match self {
            Self::Mhz5 => PIT_CLOCK_5MHZ_HZ,
            Self::Mhz8 => PIT_CLOCK_8MHZ_HZ,
            Self::Custom(hz) => hz,
        }
    }
}

/// i8253 read/write access mode (`RW1..RW0`, bits 5..4 of the mode control word).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccessMode {
    /// `0b01`: Read/write least significant byte only.
    LsbOnly,
    /// `0b10`: Read/write most significant byte only.
    MsbOnly,
    /// `0b11`: Read/write LSB first, then MSB (16-bit little-endian).
    LsbMsb,
}

/// Intel i8253 PIT Channel 2 baud rate generator model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PitBaud {
    clock: PitClock,
    access_mode: AccessMode,
    operating_mode: u8,
    bcd: bool,
    programmed: bool,
    reload_value: u16,
    write_msb_next: bool,
    pending_lsb: u8,
    read_msb_next: bool,
    latched: Option<u16>,
}

impl Default for PitBaud {
    fn default() -> Self {
        Self::new(PitClock::Mhz5)
    }
}

impl PitBaud {
    /// Creates a new PIT Channel 2 baud generator for the given PC-98 [`PitClock`].
    pub const fn new(clock: PitClock) -> Self {
        Self {
            clock,
            access_mode: AccessMode::LsbMsb,
            operating_mode: 3,
            bcd: false,
            programmed: false,
            reload_value: 0,
            write_msb_next: false,
            pending_lsb: 0,
            read_msb_next: false,
            latched: None,
        }
    }

    /// Returns the configured PIT base clock.
    pub const fn clock(&self) -> PitClock {
        self.clock
    }

    /// Changes the PIT base clock (e.g., switching between 5 MHz and 8 MHz PC-98 modes).
    pub fn set_clock(&mut self, clock: PitClock) {
        self.clock = clock;
    }

    /// Returns the active i8253 access mode for Channel 2.
    pub const fn access_mode(&self) -> AccessMode {
        self.access_mode
    }

    /// Returns the active i8253 operating mode (`0..=5`) for Channel 2.
    pub const fn operating_mode(&self) -> u8 {
        self.operating_mode
    }

    /// Returns `true` if BCD counting mode is selected.
    pub const fn is_bcd(&self) -> bool {
        self.bcd
    }

    /// Returns the raw 16-bit reload register value.
    pub const fn raw_reload(&self) -> u16 {
        self.reload_value
    }

    /// Writes a byte to the i8253 mode/command register (PC-98 port `0x77`).
    ///
    /// Writes targeting channels other than Channel 2 (`SC != 0b10`) are ignored.
    pub fn write_mode(&mut self, value: u8) {
        let channel = (value >> 6) & 0x03;
        if channel != 2 {
            return;
        }
        let rw = (value >> 4) & 0x03;
        if rw == 0 {
            // Counter latch command for Channel 2.
            self.latched = Some(self.reload_value);
            self.read_msb_next = false;
            return;
        }

        self.access_mode = match rw {
            0b01 => AccessMode::LsbOnly,
            0b10 => AccessMode::MsbOnly,
            _ => AccessMode::LsbMsb,
        };
        let mode_bits = (value >> 1) & 0x07;
        // Per i8253 datasheet, modes 6 and 7 alias to modes 2 and 3.
        self.operating_mode = match mode_bits {
            6 => 2,
            7 => 3,
            m => m,
        };
        self.bcd = (value & 0x01) != 0;
        self.write_msb_next = false;
        self.read_msb_next = false;
        self.latched = None;
    }

    /// Writes a counter byte to PIT Channel 2 (PC-98 port `0x75`).
    pub fn write_counter(&mut self, value: u8) {
        match self.access_mode {
            AccessMode::LsbOnly => {
                self.reload_value = u16::from(value);
                self.programmed = true;
            }
            AccessMode::MsbOnly => {
                self.reload_value = u16::from(value) << 8;
                self.programmed = true;
            }
            AccessMode::LsbMsb => {
                if !self.write_msb_next {
                    self.pending_lsb = value;
                    self.write_msb_next = true;
                } else {
                    self.reload_value = u16::from_le_bytes([self.pending_lsb, value]);
                    self.write_msb_next = false;
                    self.programmed = true;
                }
            }
        }
    }

    /// Reads a counter byte from PIT Channel 2 (PC-98 port `0x75`).
    pub fn read_counter(&mut self) -> u8 {
        let val = self.latched.unwrap_or(self.reload_value);
        match self.access_mode {
            AccessMode::LsbOnly => {
                self.latched = None;
                (val & 0x00FF) as u8
            }
            AccessMode::MsbOnly => {
                self.latched = None;
                (val >> 8) as u8
            }
            AccessMode::LsbMsb => {
                if !self.read_msb_next {
                    self.read_msb_next = true;
                    (val & 0x00FF) as u8
                } else {
                    self.read_msb_next = false;
                    self.latched = None;
                    (val >> 8) as u8
                }
            }
        }
    }

    /// Convenience helper to program Channel 2 in Mode 3 (Square Wave, Binary, LSB+MSB)
    /// with a 16-bit divisor.
    pub fn set_divisor(&mut self, divisor: u16) {
        self.write_mode(PIT_MODE_CH2_SQUARE_WAVE);
        let [lsb, msb] = divisor.to_le_bytes();
        self.write_counter(lsb);
        self.write_counter(msb);
    }

    /// Returns the effective counter divisor, or `None` if Channel 2 has not been programmed.
    ///
    /// Per the i8253 datasheet, a reload value of `0x0000` represents a divisor of `65,536`
    /// in binary mode (or `10,000` in BCD mode).
    pub fn divisor(&self) -> Option<u32> {
        if !self.programmed {
            return None;
        }
        if self.bcd {
            if self.reload_value == 0 {
                return Some(10_000);
            }
            let d0 = u32::from(self.reload_value & 0x000F);
            let d1 = u32::from((self.reload_value >> 4) & 0x000F);
            let d2 = u32::from((self.reload_value >> 8) & 0x000F);
            let d3 = u32::from((self.reload_value >> 12) & 0x000F);
            if d0 > 9 || d1 > 9 || d2 > 9 || d3 > 9 {
                return None;
            }
            Some(d3 * 1_000 + d2 * 100 + d1 * 10 + d0)
        } else if self.reload_value == 0 {
            Some(65_536)
        } else {
            Some(u32::from(self.reload_value))
        }
    }

    /// Returns the Channel 2 output clock frequency (`TxC`/`RxC`) in Hz.
    pub fn output_clock_hz(&self) -> Option<u32> {
        let div = self.divisor()?;
        let clk = u64::from(self.clock.hz());
        let d = u64::from(div);
        Some(((clk + d / 2) / d) as u32)
    }

    /// Computes the resulting RS-232C baud rate in bits per second for a given i8251A
    /// async prescaler (`1`, `16`, or `64`).
    ///
    /// Returns `None` if `usart_prescaler == 0` or if Channel 2 has not been programmed.
    pub fn baud_rate_bps(&self, usart_prescaler: u8) -> Option<u32> {
        if usart_prescaler == 0 {
            return None;
        }
        let div = u64::from(self.divisor()?);
        let denom = div.checked_mul(u64::from(usart_prescaler))?;
        if denom == 0 {
            return None;
        }
        let clk = u64::from(self.clock.hz());
        Some(((clk + denom / 2) / denom) as u32)
    }

    /// Computes the closest 16-bit binary i8253 reload value for a target baud rate.
    ///
    /// Returns `None` if `baud_bps == 0`, `usart_prescaler == 0`, or the required divisor
    /// falls outside `1..=65536`.
    pub fn divisor_for_baud(clock: PitClock, baud_bps: u32, usart_prescaler: u8) -> Option<u16> {
        if baud_bps == 0 || usart_prescaler == 0 {
            return None;
        }
        let denom = u64::from(baud_bps).checked_mul(u64::from(usart_prescaler))?;
        let clk = u64::from(clock.hz());
        let div = (clk + denom / 2) / denom;
        if div == 0 || div > 65_536 {
            return None;
        }
        if div == 65_536 {
            Some(0)
        } else {
            Some(div as u16)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pc98_5mhz_standard_baud_rates() {
        let mut pit = PitBaud::new(PitClock::Mhz5);
        // F-16 Fighting Falcon 2 / PC-98 9600 bps: mode 0xB6, divisor 0x0010, 16x prescaler
        pit.write_mode(PIT_MODE_CH2_SQUARE_WAVE);
        pit.write_counter(0x10);
        pit.write_counter(0x00);
        assert_eq!(pit.divisor(), Some(16));
        assert_eq!(pit.baud_rate_bps(16), Some(9_600));

        // 4800, 2400, 1200, 19200, 38400 bps on 2.4576 MHz
        for &(div, expected) in &[
            (0x0020u16, 4_800u32),
            (0x0040, 2_400),
            (0x0080, 1_200),
            (0x0008, 19_200),
            (0x0004, 38_400),
        ] {
            pit.set_divisor(div);
            assert_eq!(pit.baud_rate_bps(16), Some(expected));
            assert_eq!(
                PitBaud::divisor_for_baud(PitClock::Mhz5, expected, 16),
                Some(div)
            );
        }
    }

    #[test]
    fn pc98_8mhz_standard_baud_rates() {
        let mut pit = PitBaud::new(PitClock::Mhz8);
        // 1,996,800 / (13 * 16) = 9,600 bps exact
        pit.set_divisor(0x000D);
        assert_eq!(pit.baud_rate_bps(16), Some(9_600));
        assert_eq!(
            PitBaud::divisor_for_baud(PitClock::Mhz8, 9_600, 16),
            Some(0x000D)
        );

        pit.set_divisor(0x001A);
        assert_eq!(pit.baud_rate_bps(16), Some(4_800));
    }

    #[test]
    fn ignores_non_ch2_mode_writes_and_supports_latch_readback() {
        let mut pit = PitBaud::new(PitClock::Mhz5);
        pit.set_divisor(0x0123);
        // Channel 0 write (0x36) must not disturb Channel 2
        pit.write_mode(0x36);
        assert_eq!(pit.divisor(), Some(0x0123));

        // Latch Channel 2 (0x80) and read back LSB then MSB
        pit.write_mode(0x80);
        assert_eq!(pit.read_counter(), 0x23);
        assert_eq!(pit.read_counter(), 0x01);
    }

    #[test]
    fn zero_reload_means_65536() {
        let mut pit = PitBaud::new(PitClock::Mhz5);
        pit.set_divisor(0x0000);
        assert_eq!(pit.divisor(), Some(65_536));
    }
}
