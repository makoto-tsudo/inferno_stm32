/* STM32H753ZI memory map
 *
 * FLASH: the last two 128 KiB sectors (bank 2, sectors 6 and 7) hold the
 * settings (src/storage.rs), so 2048K - 256K are left for the program.
 *
 * RAM: AXI SRAM. The Ethernet DMA and DMA1 cannot reach DTCM (0x2000_0000),
 * so the descriptors and buffers must stay here.
 */
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 1792K
    RAM   : ORIGIN = 0x24000000, LENGTH = 512K
}
