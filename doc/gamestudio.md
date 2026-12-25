# Datel Game Studio mode

Game Studio is a PS2 disc by Datel that plays GB cartridges. It comes with a cartridge adapter for memory card slot 2. In this mode the device takes the place of that adapter, and the cartridge is a file on the SD card.

It needs PSRAM, so only the *sd2psx* firmware has it. Build with `-DSD2PSX_WITH_GAMESTUDIO=OFF` to leave it out.

## Files

Put the files in the folder `GameStudio` on the SD card. The mode creates the folder when it starts.

| File | Content |
| --- | --- |
| `NAME.gb`, `NAME.gbc` | Cartridges, up to 4 MB |
| `NAME.sav` | Battery RAM of the cartridge, and its clock. The format is the one most emulators use. |
| `!Games-to-Go.bin` | Datel's 512 KB flash cartridge, which the disc can write games to. It is always the first entry in the list, and the `!` keeps it at the top of the folder on a PC as well. Without the file it is empty. |
| `selected.txt` | The last cartridge, inserted again at the next start |

## Use

1. Set **USB Mode → Normal**, then select **Boot Mode → GameStudio**. Over USB serial, use `set mode gamestudio`. The device remembers the mode across reboots.
2. Insert the device in memory card slot 1 and start the disc.
3. Tap left or right to change the cartridge. The list has the flash cartridge first, then the ROMs in alphabetical order. Wait for **Ready**: a 1 MB ROM takes a few seconds to load.
4. To leave the mode, hold right (press both buttons for a reminder), or use `set mode normal`.

| Choose GameStudio | Loading | Cartridge inserted |
| --- | --- | --- |
| <img src="images/gui/gamestudio-menu.png" width="256" alt="Boot Mode menu with GameStudio selected"> | <img src="images/gui/gamestudio-loading.png" width="256" alt="Game Studio screen while a cartridge is loading"> | <img src="images/gui/gamestudio-active.png" width="256" alt="Game Studio screen with the cartridge type and state"> |

Serial commands in this mode:

- `set cart <file>` inserts a file from the `GameStudio` folder. The name can contain spaces.
- `card up` and `card down` step through the cartridges.
- `version` shows the cartridge, its state and the transfers.
- `set mode mass` gives a PC access to the SD card. Eject the drive to return.

## Saves

The save is written when the disc closes the cartridge RAM, or one second after the last change. The screen shows **Saving...** until then, so do not remove power before it shows **Ready** again. **SAVE FAILED** means that the SD card refused the file. It is tried again every five seconds.

Before a save is replaced, the new one is written to `NAME.sav.new`. If power is lost in between, the next start uses that file.

The device has no battery-backed time. The clock of a cartridge only runs while the device has power, and continues from the saved time.

## Supported cartridges

ROM only, MBC1, MBC2, MBC3 (with clock), MBC5 and Datel's own mapper. Some limits come from the disc and also apply to real cartridges:

- MBC1 ROMs above 512 KB and all 8 MB ROMs do not work.
- Saves of 2 KB and 64 KB are not read.

## Implementation

See the comments in [gs_protocol.h](../src/gamestudio/gs_protocol.h) and [gs_bus.c](../src/gamestudio/gs_bus.c). DAT and ACK are only driven after the host has addressed the adapter, which a PS1 never does.

`python3 tests/gamestudio/run.py` runs the tests: the mappers, the files on the SD card, and the Core 1 code with its PIO programs against a simulated PS2.
