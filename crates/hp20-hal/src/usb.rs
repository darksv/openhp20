//! HC32F460 `USBFS` (Synopsys DWC2 OTG FS) driver for `usb-device`.
//!
//! Configures the dedicated 48 MHz `UPLL` clock (`8 MHz XTAL * 48 / 8`),
//! enables the `FCG1.USBFS` clock gate, puts `PA11`/`PA12` (`DM`/`DP`) in
//! analog USBFS mode, overrides VBUS sensing via `GVBUSCFG`, and aligns the
//! DWC2 `CID` / `DOEPCTL` re-arming behavior with `synopsys-usb-otg`.

use core::sync::atomic::{AtomicU32, Ordering};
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

/// DWC2 `CID` value recognized by `synopsys-usb-otg` for cores with `GOTGCTL[7:6]`
/// VBUS override (`GVBUSCFG` on HC32F460) and OUT endpoint re-enable after RX pop.
const DWC2_COMPAT_CID: u32 = 0x0000_2000;

/// `DOEPCTL` bits: `USBAEP` (bit 15), `CNAK` (bit 26), `EPENA` (bit 31).
const DOEPCTL_USBAEP: u32 = 1 << 15;
const DOEPCTL_CNAK: u32 = 1 << 26;
const DOEPCTL_EPENA: u32 = 1 << 31;
/// `DOEPTSIZ0`: `STUPCNT = 3` (bits `[30:29]`), `PKTCNT = 1` (bit 19), `XFRSIZ = 64`.
const DOEPTSIZ0_REARM: u32 = (3 << 29) | (1 << 19) | 64;

static HARDWARE_CID: AtomicU32 = AtomicU32::new(0);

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

            // Snapshot silicon CID and program `0x0000_2000` so `synopsys-usb-otg`
            // runs its VBUS override and OUT-endpoint re-enable paths natively.
            HARDWARE_CID.store(regs::read_u32(usbfs::CID), Ordering::Relaxed);
            regs::write_u32(usbfs::CID, DWC2_COMPAT_CID);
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
/// `synopsys-usb-otg` issues a core soft reset (`CSRST`) inside `UsbBus::enable()`.
/// Calling this once immediately after building `UsbDevice` guarantees:
/// - `CID = 0x0000_2000` (if writable) so `synopsys-usb-otg` re-enables OUT endpoints,
/// - Internal Full-Speed PHY (`GUSBCFG.PHYSEL = 1`) and device mode (`FDMOD = 1`),
/// - Valid VBUS session override (`GVBUSCFG.VBUSOVEN = 1`, `VBUSVAL = 1`),
/// - A clean soft-disconnect / reconnect pulse so the host enumerates cleanly.
pub fn post_init_hc32f460() {
    // SAFETY: `USBFS` clock is already enabled by `UsbBus::enable()`.
    unsafe {
        // Re-apply compat CID in case `CSRST` reset it.
        regs::write_u32(usbfs::CID, DWC2_COMPAT_CID);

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

/// Fallback OUT-endpoint re-armer in case `USBFS.CID` is read-only in silicon.
///
/// When `USBFS.CID` holds `0x0000_2000`, `synopsys-usb-otg` re-enables `DOEPCTL`
/// itself and this function is a fast no-op. Otherwise it ensures `DOEPCTL0` and
/// any active `DOEPCTL1..5` stay armed (`EPENA | CNAK`) after control/bulk OUT transfers.
pub fn ensure_out_endpoints_armed() {
    // SAFETY: `USBFS` clock is enabled; reading `CID` and re-arming idle OUT EPs is safe.
    unsafe {
        if regs::read_u32(usbfs::CID) == DWC2_COMPAT_CID {
            return;
        }
        let ep0 = regs::read_u32(usbfs::DOEPCTL_BASE);
        if (ep0 & DOEPCTL_EPENA) == 0 {
            regs::write_u32(usbfs::DOEPTSIZ0, DOEPTSIZ0_REARM);
            regs::write_u32(usbfs::DOEPCTL_BASE, ep0 | DOEPCTL_CNAK | DOEPCTL_EPENA);
        }
        for ep in 1..6usize {
            let addr = usbfs::DOEPCTL_BASE + ep * 0x20;
            let ctl = regs::read_u32(addr);
            if (ctl & DOEPCTL_USBAEP) != 0 && (ctl & DOEPCTL_EPENA) == 0 {
                regs::write_u32(addr, ctl | DOEPCTL_CNAK | DOEPCTL_EPENA);
            }
        }
    }
}

/// Returns the current Synopsys DWC2 Core ID register (`USBFS.CID`, `0x400C_003C`).
#[must_use]
pub fn core_id() -> u32 {
    // SAFETY: Reading `USBFS.CID` has no side effects once USBFS clock is enabled.
    unsafe { regs::read_u32(usbfs::CID) }
}

/// Returns the original silicon `USBFS.CID` captured before writing the compat ID.
#[must_use]
pub fn hardware_core_id() -> u32 {
    HARDWARE_CID.load(Ordering::Relaxed)
}
