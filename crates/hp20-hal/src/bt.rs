//! Strictly read-only Bluetooth telemetry TX driver (`USART4`, `PB4` TX-only @ 115200 8N1).
//!
//! Security & safety invariants (`docs/design-v1.md` Section 6):
//! - `PB5` (`USART4_RX`) is forced into analog High-Z (`PCR_ANALOG`, `func 0`) and NEVER muxed
//!   to `USART4`.
//! - `USART4.CR1` keeps `RE = 0`, `RIE = 0`, `EIE = 0` at all times. Zero RX buffer or command
//!   parser exists anywhere in the firmware.
//! - Default `OFF` mode non-blockingly blind-fires `AT+SBSW0\r\n` + `AT+SSSW0\r\n` twice
//!   (`60 ms` spacing across `20 ms` ticks), then parks `PB4 = HIGH`, clears `USART4.CR1`,
//!   and gates `FCG1` bit 27 without ever stalling the `20 ms` base loop.
//! - `RO TELEM` mode uses a non-blocking 256-byte ring buffer drained in the main loop without
//!   ever blocking or feeding the hardware watchdog.

use crate::{
    gpio::{self, Level, PCR_ANALOG, PCR_OUT_ENABLE, Port},
    regs::{self, fcg, usart4},
};

/// `FCG1` bit 27 enables `M4_USART4` (0 = enabled, 1 = clock gated).
const FCG1_USART4_BIT: u32 = 1 << 27;
/// `PB4` alternate function `0x24` = `USART4_TX` (verified in stock V1.8 `0x2834C`).
const GPIO_FUNC_USART4_TX: u8 = 0x24;
/// `BRR` for 115200 bps at `PCLK1 = 100 MHz`, `PR = 0` (`/1`), `OVER8 = 0` (`16x`):
/// `100_000_000 / (16 * 54) = 115_740.7 bps` (+0.47% error; `DIV_INTEGER = 53 = 0x35`).
const BRR_115200_PCLK100M: u32 = (53 << 8) | 0x7F;
/// `USART4.CR1`: bit 3 (`TE`) ONLY (`RE = 0`, `RIE = 0`, `EIE = 0`).
const CR1_TX_ONLY: u32 = 1 << 3;
/// `USART4.CR2`: 1 stop bit, internal clock (`0x0800`, verified in stock V1.8 `0x2836A`).
const CR2_DEFAULT: u32 = 0x0800;
/// `USART4.SR` bit 7 = `TXE` (TX data register empty), bit 6 = `TC` (TX complete).
const SR_TXE: u32 = 1 << 7;
const SR_TC: u32 = 1 << 6;

const RING_CAP: usize = 256;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BtState {
    ParkedOff,
    DisableWaitPass2 { rem_ms: u16 },
    DisableFinishing,
    ReadOnly,
}

/// Strictly TX-only non-blocking Bluetooth driver (`PB4` TX, `PB5` RX physically disconnected).
pub struct BtTx {
    state: BtState,
    ring: [u8; RING_CAP],
    head: usize,
    tail: usize,
}

impl BtTx {
    /// Initializes `PB5` as analog High-Z (RX permanently disconnected) and starts with
    /// `USART4` parked and clock-gated.
    #[must_use]
    pub fn new_disconnected() -> Self {
        park_rx_analog();
        park_tx_and_gate_clock();
        Self {
            state: BtState::ParkedOff,
            ring: [0; RING_CAP],
            head: 0,
            tail: 0,
        }
    }

    /// Starts non-blocking radio-disable sequence (`AT+SBSW0` + `AT+SSSW0` twice, `60 ms` apart),
    /// then parks `PB4 = HIGH` and gates `USART4` clock (`FCG1` bit 27).
    pub fn disable_radio_and_gate(&mut self) {
        self.clear_ring();
        enable_usart4_tx_only();
        self.push_raw(b"AT+SBSW0\r\nAT+SSSW0\r\n");
        self.state = BtState::DisableWaitPass2 { rem_ms: 60 };
    }

    /// Enables strictly read-only BLE telemetry streaming (`AT+SBNOpenHP20`, BLE on, SPP off).
    pub fn enable_readonly_telemetry(&mut self) {
        self.clear_ring();
        enable_usart4_tx_only();
        self.state = BtState::ReadOnly;
        self.push_raw(b"AT+SBNOpenHP20\r\nAT+SBSW1\r\nAT+SSSW0\r\n");
    }

    /// Returns `true` when `RO TELEM` TX mode is active.
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        matches!(self.state, BtState::ReadOnly)
    }

    /// Enqueues a telemetry frame into the non-blocking TX ring buffer.
    ///
    /// Drops the frame cleanly if the buffer does not have enough space (never blocks).
    pub fn enqueue_bytes(&mut self, data: &[u8]) {
        if !self.is_enabled() {
            return;
        }
        self.push_raw(data);
    }

    /// Advances the non-blocking disable state machine (call every `20 ms` base tick).
    pub fn step_20ms(&mut self, dt_ms: u16) {
        match self.state {
            BtState::DisableWaitPass2 { rem_ms } => {
                if self.head == self.tail {
                    let next = rem_ms.saturating_sub(dt_ms);
                    if next == 0 {
                        self.push_raw(b"AT+SBSW0\r\nAT+SSSW0\r\n");
                        self.state = BtState::DisableFinishing;
                    } else {
                        self.state = BtState::DisableWaitPass2 { rem_ms: next };
                    }
                }
            }
            BtState::DisableFinishing => {
                if self.head == self.tail {
                    // SAFETY: `USART4` clock is active while finishing disable transmission.
                    let sr = unsafe { regs::read_u32(usart4::SR) };
                    if (sr & SR_TC) != 0 {
                        park_tx_and_gate_clock();
                        self.state = BtState::ParkedOff;
                    }
                }
            }
            BtState::ParkedOff | BtState::ReadOnly => {}
        }
    }

    /// Drains ready bytes into `USART4.DR` without blocking (call every loop iteration).
    pub fn drain_nonblocking(&mut self) {
        if self.state == BtState::ParkedOff {
            return;
        }
        for _ in 0..32 {
            if self.head == self.tail {
                break;
            }
            // SAFETY: `USART4` clock is enabled in all non-parked states.
            let sr = unsafe { regs::read_u32(usart4::SR) };
            if (sr & SR_TXE) == 0 {
                break;
            }
            let byte = self.ring[self.tail];
            self.tail = (self.tail + 1) % RING_CAP;
            // SAFETY: `TXE == 1`, writing low 16 bits of `DR` starts transmission.
            unsafe {
                regs::write_u16(usart4::DR, u16::from(byte));
            }
        }
    }

    fn push_raw(&mut self, data: &[u8]) {
        if data.len() > self.free_space() {
            return;
        }
        for &b in data {
            self.ring[self.head] = b;
            self.head = (self.head + 1) % RING_CAP;
        }
    }

    fn clear_ring(&mut self) {
        self.head = 0;
        self.tail = 0;
    }

    fn free_space(&self) -> usize {
        let used = (self.head + RING_CAP - self.tail) % RING_CAP;
        (RING_CAP - 1).saturating_sub(used)
    }
}

fn park_rx_analog() {
    gpio::set_func(Port::B, 5, 0);
    gpio::configure_pin(Port::B, 5, PCR_ANALOG);
}

fn park_tx_and_gate_clock() {
    // SAFETY: Disables `USART4` CR1 (`TE=0, RE=0`) and gates `FCG1` bit 27.
    unsafe {
        let fcg1 = regs::read_u32(fcg::FCG1);
        if (fcg1 & FCG1_USART4_BIT) == 0 {
            regs::write_u32(usart4::CR1, 0);
        }
        regs::write_u32(fcg::FCG1, fcg1 | FCG1_USART4_BIT);
    }
    gpio::write_pin(Port::B, 4, Level::High);
    gpio::set_func(Port::B, 4, 0);
    gpio::configure_pin(Port::B, 4, PCR_OUT_ENABLE);
    gpio::write_pin(Port::B, 4, Level::High);
}

fn enable_usart4_tx_only() {
    park_rx_analog();
    gpio::set_func(Port::B, 4, GPIO_FUNC_USART4_TX);
    // SAFETY: Verified `USART4` (`0x4002_1400`) init sequence from stock V1.8 (`0x126FC`, `0x28354`).
    unsafe {
        let fcg1 = regs::read_u32(fcg::FCG1);
        regs::write_u32(fcg::FCG1, fcg1 & !FCG1_USART4_BIT);

        regs::write_u32(usart4::CR1, 0);
        regs::write_u32(usart4::CR2, CR2_DEFAULT);
        regs::write_u32(usart4::CR3, 0);
        regs::write_u32(usart4::PR, 0);
        regs::write_u32(usart4::BRR, BRR_115200_PCLK100M);
        regs::write_u32(usart4::CR1, CR1_TX_ONLY);
    }
}
