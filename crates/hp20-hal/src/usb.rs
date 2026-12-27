//! HC32F460 `USBFS` (Synopsys DWC2 OTG FS) driver for `usb-device`.
//!
//! Configures the dedicated 48 MHz `UPLL` clock (`8 MHz XTAL * 48 / 8`),
//! enables the `FCG1.USBFS` clock gate, puts `PA11`/`PA12` (`DM`/`DP`) in
//! analog USBFS mode, and overrides VBUS sensing via `GVBUSCFG` so the device
//! enumerates cleanly without requiring `PA9` VBUS wiring.

use synopsys_usb_otg::{UsbBus, UsbPeripheral};
use usb_device::class_prelude::UsbBusAllocator;

use crate::{
    clock,
    gpio::{self, PCR_ANALOG, Port},
    regs::{self, cmu, fcg, usbfs},
};

/// `FCG1` bit 8 enables the `USBFS` peripheral clock (0 = enabled).
const FCG1_USBFS_BIT: u32 = 1 << 8;
/// `CMU_OSCSTBSR` bit 6 indicates `UPLL` has locked.
const OSCSTBSR_UPLLSTBF: u8 = 1 << 6;
/// `UPLLM = 0` (/1), `UPLLN = 47` (*48 -> 384 MHz VCO), `UPLLP=Q=R = 7` (/8 -> 48.000 MHz).
const UPLLCFGR_48MHZ: u32 = 0x7770_2F00;
/// `CMU_UFSCKCFGR.USBCKS = 11` (`ClkUsbSrcUpllp`) in bits `[7:4]`.
const UFSCKCFGR_UPLLP: u8 = 0xB0;
/// HC32F460 alternate function index for `USBFS` (`Func_UsbF = 10`).
const GPIO_FUNC_USBFS: u8 = 10;

/// `GVBUSCFG`: `VBUSOVEN` (bit 6) | `VBUSVAL` (bit 7).
const GVBUSCFG_FORCE_VALID: u32 = (1 << 6) | (1 << 7);
/// `GUSBCFG`: `PHYSEL` (bit 6, internal FS PHY) | `FDMOD` (bit 30, force device mode).
const GUSBCFG_FS_DEVICE: u32 = (1 << 6) | (1 << 30);
/// `DCTL`: `SDIS` (bit 1, soft disconnect).
const DCTL_SDIS: u32 = 1 << 1;

/// Type alias for the HP20 `synopsys-usb-otg` bus implementation.
pub type Hp20UsbBus = UsbBus<Hp20Usb>;

/// Marker peripheral for the HC32F460 `M4_USBFS` Synopsys DWC2 core.
#[derive(Debug)]
pub struct Hp20Usb;

// SAFETY: `M4_USBFS` on HC32F460 is a Synopsys DWC2 Full-Speed OTG core at `0x400C_0000`
// with 6 bidirectional endpoints (`0..=5`) and a 1.25 KB (320-word) packet FIFO.
unsafe impl UsbPeripheral for Hp20Usb {
    const REGISTERS: *const () = usbfs::BASE as *const ();
    const HIGH_SPEED: bool = false;
    const FIFO_DEPTH_WORDS: usize = 320;
    const ENDPOINT_COUNT: usize = 6;

    fn enable() {
        clock::unlock_peripherals();

        // SAFETY: Verified HC32F460 UPLL, FCG1, and USBFS GPIO register setup.
        unsafe {
            // Stop UPLL before changing its multipliers if it was already running.
            if (regs::read_u8(cmu::OSCSTBSR) & OSCSTBSR_UPLLSTBF) != 0 {
                regs::write_u8(cmu::UPLLCR, 1);
                clock::delay_us(500);
            }

            // Configure UPLL for exact 48.000 MHz output from 8 MHz XTAL.
            regs::write_u32(cmu::UPLLCFGR, UPLLCFGR_48MHZ);
            regs::write_u8(cmu::UPLLCR, 0);
            for _ in 0..200_000u32 {
                if (regs::read_u8(cmu::OSCSTBSR) & OSCSTBSR_UPLLSTBF) != 0 {
                    break;
                }
                cortex_m::asm::nop();
            }

            // Route 48 MHz UPLLP to USBFS and ungate USBFS peripheral clock.
            regs::write_u8(cmu::UFSCKCFGR, UFSCKCFGR_UPLLP);
            let fcg1 = regs::read_u32(fcg::FCG1);
            regs::write_u32(fcg::FCG1, fcg1 & !FCG1_USBFS_BIT);
        }

        // Put PA11 (USB_DM) and PA12 (USB_DP) in analog USBFS mode so the
        // internal Full-Speed transceiver owns D- and D+.
        gpio::configure_pin(Port::A, 11, PCR_ANALOG);
        gpio::configure_pin(Port::A, 12, PCR_ANALOG);
        gpio::set_func(Port::A, 11, GPIO_FUNC_USBFS);
        gpio::set_func(Port::A, 12, GPIO_FUNC_USBFS);
    }

    fn ahb_frequency_hz(&self) -> u32 {
        clock::SYSCLK_HZ
    }
}

/// Creates a `usb-device` bus allocator backed by the HC32F460 `USBFS` peripheral.
#[must_use]
pub fn new_bus(ep_memory: &'static mut [u32]) -> UsbBusAllocator<Hp20UsbBus> {
    UsbBus::new(Hp20Usb, ep_memory)
}

/// Applies HC32F460-specific DWC2 overrides after `UsbDeviceBuilder::build()`.
///
/// `synopsys-usb-otg` issues a core soft reset (`CSRST`) inside `UsbBus::enable()`
/// and only sets `GOTGCTL`/`GVBUSCFG` VBUS override bits for known STM32 core IDs.
/// Calling this once immediately after building `UsbDevice` guarantees:
/// - Internal Full-Speed PHY (`GUSBCFG.PHYSEL = 1`) and device mode (`FDMOD = 1`),
/// - Valid VBUS session override (`GVBUSCFG.VBUSOVEN = 1`, `VBUSVAL = 1`),
/// - A clean soft-disconnect / reconnect pulse so the host enumerates cleanly.
pub fn post_init_hc32f460() {
    // SAFETY: `USBFS` clock is already enabled by `UsbBus::enable()`.
    unsafe {
        // Soft-disconnect while adjusting PHY / VBUS bits.
        let dctl = regs::read_u32(usbfs::DCTL);
        regs::write_u32(usbfs::DCTL, dctl | DCTL_SDIS);
        clock::delay_ms(10);

        // Select internal FS transceiver and force device mode.
        let gusbcfg = regs::read_u32(usbfs::GUSBCFG);
        regs::write_u32(usbfs::GUSBCFG, gusbcfg | GUSBCFG_FS_DEVICE);
        clock::delay_ms(25);

        // Force B-device VBUS session valid regardless of PA9 state.
        let gvbuscfg = regs::read_u32(usbfs::GVBUSCFG);
        regs::write_u32(usbfs::GVBUSCFG, gvbuscfg | GVBUSCFG_FORCE_VALID);

        // Reconnect D+ pull-up so the USB host starts enumeration.
        let dctl = regs::read_u32(usbfs::DCTL);
        regs::write_u32(usbfs::DCTL, dctl & !DCTL_SDIS);
    }
}

/// Returns the Synopsys DWC2 Core ID register (`USBFS.CID`, `0x400C_003C`).
#[must_use]
pub fn core_id() -> u32 {
    // SAFETY: Reading `USBFS.CID` has no side effects once USBFS clock is enabled.
    unsafe { regs::read_u32(usbfs::CID) }
}
