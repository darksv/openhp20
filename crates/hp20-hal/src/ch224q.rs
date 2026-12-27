//! Bit-banged open-drain I2C driver for the `CH224Q` USB-PD controller on `PB12`/`PB13`.

use crate::{
    clock,
    gpio::{self, Level, PCR_OPEN_DRAIN, PCR_OUT_ENABLE, PCR_PULL_UP, Port},
};

const CH224Q_ADDR: u8 = 0x22;
const REG_STATUS: u8 = 0x09;
const REG_CUR_LIMIT: u8 = 0x50;
const SCL_PIN: u8 = 12; // PB12
const SDA_PIN: u8 = 13; // PB13

/// Snapshot read from the `CH224Q` USB-PD sink controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PdInfo {
    /// Maximum negotiated current in milliamps (`reg 0x50 * 50 mA`).
    pub max_current_ma: u16,
    /// Raw status byte from register `0x09`.
    pub status_reg: u8,
}

/// Configures `PB12` (SCL) and `PB13` (SDA) as open-drain GPIO with pull-ups.
pub fn init() {
    gpio::write_pin(Port::B, SCL_PIN, Level::High);
    gpio::write_pin(Port::B, SDA_PIN, Level::High);
    gpio::set_func(Port::B, SCL_PIN, 0);
    gpio::set_func(Port::B, SDA_PIN, 0);
    gpio::configure_pin(
        Port::B,
        SCL_PIN,
        PCR_OUT_ENABLE | PCR_OPEN_DRAIN | PCR_PULL_UP,
    );
    gpio::configure_pin(
        Port::B,
        SDA_PIN,
        PCR_OUT_ENABLE | PCR_OPEN_DRAIN | PCR_PULL_UP,
    );
}

/// Queries `CH224Q` at 7-bit address `0x22` for PD status and maximum negotiated current.
///
/// Returns `None` if the chip does not acknowledge (e.g., DC barrel power or non-PD 5V host port).
pub fn read_pd_info() -> Option<PdInfo> {
    let cur_raw = read_reg(CH224Q_ADDR, REG_CUR_LIMIT)?;
    let status_reg = read_reg(CH224Q_ADDR, REG_STATUS).unwrap_or(0);
    Some(PdInfo {
        max_current_ma: u16::from(cur_raw) * 50,
        status_reg,
    })
}

fn read_reg(addr7: u8, reg: u8) -> Option<u8> {
    i2c_start();
    if !i2c_write_byte(addr7 << 1) {
        i2c_stop();
        return None;
    }
    if !i2c_write_byte(reg) {
        i2c_stop();
        return None;
    }
    i2c_start();
    if !i2c_write_byte((addr7 << 1) | 1) {
        i2c_stop();
        return None;
    }
    let val = i2c_read_byte_nack();
    i2c_stop();
    Some(val)
}

#[inline]
fn i2c_delay() {
    clock::delay_us(5); // ~100 kHz I2C
}

fn scl_high() {
    gpio::write_pin(Port::B, SCL_PIN, Level::High);
    // Allow brief clock stretching if the slave holds SCL low.
    for _ in 0..200u16 {
        if gpio::read_pin(Port::B, SCL_PIN) == Level::High {
            break;
        }
        clock::delay_us(1);
    }
}

fn i2c_start() {
    gpio::write_pin(Port::B, SDA_PIN, Level::High);
    scl_high();
    i2c_delay();
    gpio::write_pin(Port::B, SDA_PIN, Level::Low);
    i2c_delay();
    gpio::write_pin(Port::B, SCL_PIN, Level::Low);
    i2c_delay();
}

fn i2c_stop() {
    gpio::write_pin(Port::B, SDA_PIN, Level::Low);
    i2c_delay();
    scl_high();
    i2c_delay();
    gpio::write_pin(Port::B, SDA_PIN, Level::High);
    i2c_delay();
}

fn i2c_write_byte(mut byte: u8) -> bool {
    for _ in 0..8 {
        let level = if (byte & 0x80) != 0 {
            Level::High
        } else {
            Level::Low
        };
        gpio::write_pin(Port::B, SDA_PIN, level);
        i2c_delay();
        scl_high();
        i2c_delay();
        gpio::write_pin(Port::B, SCL_PIN, Level::Low);
        i2c_delay();
        byte <<= 1;
    }
    // Release SDA and sample ACK
    gpio::write_pin(Port::B, SDA_PIN, Level::High);
    i2c_delay();
    scl_high();
    i2c_delay();
    let ack = gpio::read_pin(Port::B, SDA_PIN) == Level::Low;
    gpio::write_pin(Port::B, SCL_PIN, Level::Low);
    i2c_delay();
    ack
}

fn i2c_read_byte_nack() -> u8 {
    gpio::write_pin(Port::B, SDA_PIN, Level::High);
    let mut byte = 0u8;
    for _ in 0..8 {
        byte <<= 1;
        i2c_delay();
        scl_high();
        i2c_delay();
        if gpio::read_pin(Port::B, SDA_PIN) == Level::High {
            byte |= 1;
        }
        gpio::write_pin(Port::B, SCL_PIN, Level::Low);
    }
    // Send NACK (SDA high)
    gpio::write_pin(Port::B, SDA_PIN, Level::High);
    i2c_delay();
    scl_high();
    i2c_delay();
    gpio::write_pin(Port::B, SCL_PIN, Level::Low);
    i2c_delay();
    byte
}
