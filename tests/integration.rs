//! Integration tests for `i8251a`: F-16 Fighting Falcon 2 init sequence, deterministic
//! 2-peer null-modem exchange, error/handshake flags, and PC-98 `INT 19h` buffered RS-232C.

use i8251a::{
    connect_null_modem, connect_pc98_null_modem, BaudFactor, CharLength, InitState,
    Int19InitParams, Int19Status, Parity, Pc98Serial, PitBaud, PitClock, StopBits, CMD_DTR, CMD_ER,
    CMD_IR, CMD_RTS, CMD_RX_EN, CMD_SBRK, CMD_TX_EN, I8251A, PIT_MODE_CH2_SQUARE_WAVE, STAT_DSR,
    STAT_FE, STAT_OE, STAT_RX_RDY, STAT_SYNDET_BD, STAT_TX_EMPTY, STAT_TX_RDY,
};

#[test]
fn f16_fighting_falcon_2_init_sequence_and_9600_bps() {
    let mut pit = PitBaud::new(PitClock::Mhz5);
    pit.write_mode(PIT_MODE_CH2_SQUARE_WAVE); // 0xB6
    pit.write_counter(0x10); // divisor LSB
    pit.write_counter(0x00); // divisor MSB

    let mut usart = I8251A::new();
    // Exact software reset & init sequence: 0x00, 0x00, 0x00, 0x40 -> 0x4E (8N1 16x) -> 0x37
    usart.write_control(0x00);
    usart.write_control(0x00);
    usart.write_control(0x00);
    usart.write_control(CMD_IR);
    assert_eq!(usart.init_state(), InitState::ExpectMode);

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

    let prescaler = usart.mode().baud_factor().prescaler().unwrap();
    assert_eq!(prescaler, 16);
    assert_eq!(pit.divisor(), Some(0x0010));
    assert_eq!(pit.baud_rate_bps(prescaler), Some(9_600));

    let status = usart.read_status();
    assert_ne!(status & STAT_TX_RDY, 0);
    assert_ne!(status & STAT_TX_EMPTY, 0);
    assert_eq!(status & STAT_RX_RDY, 0);
}

#[test]
fn deterministic_two_peer_null_modem_exchange_and_handshaking() {
    let mut peer_a = I8251A::<4>::with_buffer_capacity();
    let mut peer_b = I8251A::<4>::with_buffer_capacity();

    for peer in [&mut peer_a, &mut peer_b] {
        for &b in &[0x00, 0x00, 0x00, CMD_IR, 0x4E, 0x37] {
            peer.write_control(b);
        }
    }

    // Before cable tick, DSR is low on both peers
    assert_eq!(peer_a.read_status() & STAT_DSR, 0);
    assert_eq!(peer_b.read_status() & STAT_DSR, 0);

    // Queue bidirectional packets
    let msg_a = b"F16!";
    let msg_b = b"ACK!";
    for &b in msg_a {
        peer_a.write_data(b);
    }
    for &b in msg_b {
        peer_b.write_data(b);
    }
    assert_eq!(peer_a.read_status() & STAT_TX_RDY, 0); // 4/4 full
    assert_eq!(peer_a.read_status() & STAT_TX_EMPTY, 0);

    let xfer = connect_null_modem(&mut peer_a, &mut peer_b);
    assert_eq!(xfer.a_to_b, 4);
    assert_eq!(xfer.b_to_a, 4);
    assert_eq!(xfer.dropped_at_a, 0);
    assert_eq!(xfer.dropped_at_b, 0);

    // DTR <-> DSR and RTS <-> CTS handshaking propagated
    assert_ne!(peer_a.read_status() & STAT_DSR, 0);
    assert_ne!(peer_b.read_status() & STAT_DSR, 0);
    assert!(peer_a.cts());
    assert!(peer_b.cts());
    assert_ne!(peer_a.read_status() & STAT_RX_RDY, 0);
    assert_ne!(peer_b.read_status() & STAT_RX_RDY, 0);
    assert_ne!(peer_a.read_status() & STAT_TX_EMPTY, 0);
    assert_ne!(peer_b.read_status() & STAT_TX_EMPTY, 0);

    // Overrun test: Peer A sends another byte while Peer B's 4-byte RX ring is still full
    peer_a.write_data(0x99);
    let overrun_xfer = connect_null_modem(&mut peer_a, &mut peer_b);
    assert_eq!(overrun_xfer.a_to_b, 0);
    assert_eq!(overrun_xfer.dropped_at_b, 1);
    assert_ne!(peer_b.read_status() & STAT_OE, 0);

    // Clear OE on Peer B with ER command, then read all 4 intact bytes
    peer_b.write_control(CMD_TX_EN | CMD_RX_EN | CMD_DTR | CMD_RTS | CMD_ER);
    assert_eq!(peer_b.read_status() & STAT_OE, 0);

    let mut rx_b = [0u8; 4];
    for slot in &mut rx_b {
        *slot = peer_b.read_data();
    }
    assert_eq!(&rx_b, msg_a);

    let mut rx_a = [0u8; 4];
    for slot in &mut rx_a {
        *slot = peer_a.read_data();
    }
    assert_eq!(&rx_a, msg_b);

    // Deasserting RTS on Peer B blocks Peer A's TX via CTS; asserting SBRK sets BD on peer
    peer_b.write_control(CMD_TX_EN | CMD_RX_EN | CMD_DTR | CMD_SBRK); // RTS=0, SBRK=1
    peer_a.write_data(0x55);
    let blocked = connect_null_modem(&mut peer_a, &mut peer_b);
    assert_eq!(blocked.a_to_b, 0);
    assert!(!peer_a.cts());
    assert_ne!(peer_a.read_status() & STAT_SYNDET_BD, 0);
    assert_eq!(peer_a.tx_len(), 1); // still queued until CTS returns
}

#[test]
fn null_modem_framing_mismatch_sets_fe() {
    let mut peer_a = I8251A::new();
    let mut peer_b = I8251A::new();

    // Peer A: 8N1 16x (0x4E); Peer B: 7E1 16x (0x7A)
    peer_a.write_control(0x4E);
    peer_a.write_control(0x37);
    peer_b.write_control(0x7A);
    peer_b.write_control(0x37);

    peer_a.write_data(0x41);
    let xfer = connect_null_modem(&mut peer_a, &mut peer_b);
    assert_eq!(xfer.a_to_b, 1);
    assert_ne!(peer_b.read_status() & STAT_FE, 0);
}

#[test]
fn int19_buffered_two_peer_exchange_and_status() {
    let mut host = Pc98Serial::new(PitClock::Mhz5);
    let mut remote = Pc98Serial::new(PitClock::Mhz8);

    // Both initialize at 9600 bps 8N1 via INT 19h AH=00 (despite different PIT base clocks!)
    assert_eq!(
        host.int19_init(Int19InitParams::standard_8n1(7)),
        Int19Status::Ok
    );
    assert_eq!(
        remote.int19_init(Int19InitParams::standard_8n1(7)),
        Int19Status::Ok
    );
    assert_eq!(host.baud_rate_bps(), Some(9_600));
    assert_eq!(remote.baud_rate_bps(), Some(9_600));

    // Enable IRQ4 buffered RX on host; leave remote in direct (non-IRQ) mode
    assert_eq!(host.int19_set_rx_irq(true), Int19Status::Ok);
    assert!(host.int19_line_status().irq4_enabled);
    assert!(!remote.int19_line_status().irq4_enabled);

    // Send frames in both directions via INT 19h AH=03
    for &b in b"PING" {
        assert_eq!(host.int19_send(b), Int19Status::Ok);
    }
    for &b in b"PONG!" {
        assert_eq!(remote.int19_send(b), Int19Status::Ok);
    }

    let xfer = connect_pc98_null_modem(&mut host, &mut remote);
    assert_eq!(xfer.a_to_b, 4);
    assert_eq!(xfer.b_to_a, 5);

    // AH=05 buffer status reflects BIOS ring on host and hardware RX on remote
    let host_buf = host.int19_buffer_status();
    assert_eq!(host_buf.rx_buffered, 5);
    assert!(!host_buf.rx_overflow);
    assert!(host_buf.tx_ready);

    let remote_buf = remote.int19_buffer_status();
    assert_eq!(remote_buf.rx_buffered, 4);

    // AH=06 line status confirms DSR/CTS/DTR/RTS active after null-modem connect
    let host_line = host.int19_line_status();
    assert!(host_line.dsr && host_line.cts && host_line.dtr && host_line.rts);
    assert!(!host_line.irq4_pending); // already drained into BIOS RX ring

    // Receive via INT 19h AH=04
    let mut got_host = [0u8; 5];
    for slot in &mut got_host {
        *slot = host.int19_receive().unwrap();
    }
    assert_eq!(&got_host, b"PONG!");
    assert_eq!(host.int19_receive(), Err(Int19Status::NoData));

    let mut got_remote = [0u8; 4];
    for slot in &mut got_remote {
        *slot = remote.int19_receive().unwrap();
    }
    assert_eq!(&got_remote, b"PING");
    assert_eq!(remote.int19_receive(), Err(Int19Status::NoData));
}
