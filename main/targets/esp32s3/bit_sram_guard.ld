/* CircuitMess Bit build: only the snapshot dump bank (0x3fcd0000, 64 KiB) is
 * used, so only its 128 KiB-aligned block 0x3fcc0000-0x3fce0000 is reserved
 * (ESP-SDR's continuous ring is not used). This frees 64 KiB for the BLE stack. */
ASSERT(_iram_end <= 0x403a0000, "S3 RF dump block overlaps IRAM")
ASSERT(_data_end <= 0x3fcc0000, "S3 RF dump block overlaps data")
ASSERT(_bss_end <= 0x3fcc0000, "S3 RF dump block overlaps BSS")
