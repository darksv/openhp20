/* HC32F460 memory map for Alientek HP20 application image.
 * Bootloader occupies 0x00000000..0x00009FFF (40 KB) and is never touched.
 * Top 24 KB (0x0007A000..0x0007FFFF) is reserved for NV settings storage.
 * Keep initial SP strictly inside 0x20000000..0x2001FFFF (e.g. 0x2001E000)
 * so Alientek's IAP stack-pointer check `(SP & 0x2FFE0000) == 0x20000000` passes!
 */
MEMORY
{
  FLASH : ORIGIN = 0x0000A000, LENGTH = 448K
  RAM   : ORIGIN = 0x20000000, LENGTH = 120K
}
