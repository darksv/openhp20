/* HC32F460 memory map for Alientek HP20 application image.
 * Bootloader occupies 0x00000000..0x00009FFF (40 KB) and is never touched.
 * Top 24 KB (0x0007A000..0x0007FFFF) is reserved for NV settings storage.
 * Contiguous SRAMH + SRAM1 + SRAM2 = 160 KB (0x1FFF8000..0x20020000).
 * (SRAM3 adds 28 KB to 0x20027000; the final 4 KB SRAM_RET lives at 0x200F0000.)
 */
MEMORY
{
  FLASH : ORIGIN = 0x0000A000, LENGTH = 448K
  RAM   : ORIGIN = 0x1FFF8000, LENGTH = 160K
}
