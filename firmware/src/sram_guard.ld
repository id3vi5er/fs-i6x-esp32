ASSERT(_iram_end <= 0x403a0000, "IRAM ragt in den Mitschnittspeicher")
ASSERT(_data_end <= 0x3fca0000, "Daten ragen in den Mitschnittspeicher")
ASSERT(_bss_end <= 0x3fca0000, "BSS ragt in den Mitschnittspeicher")
