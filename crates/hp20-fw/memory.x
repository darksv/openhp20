/* HC32F460 memory map for Alientek HP20 application image.
 *
 * - 0x00000000..0x00009FFF (40 KB): factory WinUSB bootloader (never touched).
 * - 0x0000A000..0x0000A3FF (1 KB):  application Cortex-M4 vector table.
 * - 0x0000C800..0x0000C807 (8 B):   reserved 0xFF slot written by bootloader
 *                                   `SendDataEnd` (0x14) with app version & CRC.
 * - 0x0000C810..0x00079FFF (~438 KB): application `.text` and `.rodata`.
 * - 0x0007A000..0x0007FFFF (24 KB): NV settings & calibration storage.
 *
 * Keep initial SP strictly inside 0x20000000..0x2001FFFF (0x2001E000) so
 * Alientek's IAP stack-pointer check `(SP & 0x2FFE0000) == 0x20000000` passes.
 * The last word of SRAM3 (0x20026FFC) is the factory bootloader reset mailbox.
 */
MEMORY
{
  FLASH : ORIGIN = 0x0000A000, LENGTH = 448K
  RAM   : ORIGIN = 0x20000000, LENGTH = 120K
}

_stext = 0x0000C810;
