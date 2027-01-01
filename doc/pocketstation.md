# PocketStation mode

The PocketStation (SCPH-4000) is Sony's memory card with an LCD, buttons and its own ARM processor. Some PS1 and PS2 games download mini-games to it or exchange data with it. In this mode the device becomes a PocketStation: the real PocketStation BIOS runs on an emulated ARM7, answers the console in the memory card slot, and shows its LCD on the display.

It needs PSRAM and the display, so only the *sd2psx* firmware has it. Build with `-DSD2PSX_WITH_POCKETSTATION=OFF` to leave it out. The mode is experimental. It has no sound and no infrared.

## Files

Put the files in the folder `PocketStation` on the SD card. The mode creates the folder when it starts.

| File | Content |
| --- | --- |
| `J110.bin`, `J061.bin` or `BIOS.bin` | The PocketStation BIOS, 16 KB, dumped from your own PocketStation. The first of these names that exists is used. |
| `PocketStation.mcr` | The flash of the PocketStation: a 128 KB PS1 memory card image with its saves and downloaded programs. It is created empty if it is missing, and can be opened with PS1 memory card tools. |

## Use

1. Set **USB Mode → Normal**, then select **Boot Mode → PocketStation**. Over USB serial, use `set mode pocketstation`.
2. Insert the device in a memory card slot and start the game.
3. Use the buttons as the PocketStation's:
   - tap left or right for **Left** or **Right**
   - hold left for **Down**
   - hold right for **Action** (the round button)
   - **Up** has no button; use `pks press u` over USB serial or the remote pad below.
4. To leave the mode, use `set mode normal` (or `set mode ps1` / `set mode ps2`), or power the device off. The mode is not kept after a reboot.

| Choose PocketStation | Running | LED on, Action pressed |
| --- | --- | --- |
| <img src="images/gui/pocketstation-menu.png" width="256" alt="Boot Mode menu with PocketStation selected"> | <img src="images/gui/pocketstation-active.png" width="256" alt="PocketStation screen with the clock on the LCD"> | <img src="images/gui/pocketstation-led.png" width="256" alt="PocketStation screen with the LED on and the Action button highlighted"> |

The LCD is shown at twice its size in the middle of the display. The side strips show:

- top left: a PocketStation
- top right: the red LED, filled while it is on
- under the LED: **SAVE** while changes are not written to the SD card yet, **OUT** while the PocketStation is out of the slot, **ERR** when saving failed
- the button hints, shown inverted while the button is pressed

| Saving | Out of the slot | Error |
| --- | --- | --- |
| <img src="images/gui/pocketstation-saving.png" width="256" alt="PocketStation screen showing SAVE"> | <img src="images/gui/pocketstation-out.png" width="256" alt="PocketStation screen showing OUT"> | <img src="images/gui/pocketstation-error.png" width="256" alt="PocketStation screen showing No BIOS"> |

The errors are **No SD card**, **No memory**, **No BIOS** (no BIOS file with a size of 16 KB) and **Card error** (`PocketStation.mcr` cannot be created or is not 128 KB).

## In and out of the slot

A PocketStation knows whether it is in a console. The device sees this on the memory card port: the PocketStation goes in the slot when the console has been on for 0.1 s, and out of it when the console has been off or absent for 0.3 s. Some programs only run out of the slot, others only in it.

Hold both buttons for 8 seconds to take it out of the slot or put it back by hand. Over USB serial, use `pks undock` and `pks dock`. The setting stays until the next change.

## Saves

What the console or the PocketStation writes goes to `PocketStation.mcr` 0.3 seconds after the last write. **SAVE** is shown until then, so do not remove power while it is shown. If the SD card refuses the write, **ERR** is shown and it is tried again every five seconds. Leaving the mode writes what is still pending.

## Clock

The device has no battery-backed clock. The PocketStation starts at 1999-01-01 each time the mode starts, like a real one after a battery change. Set it in the PocketStation's own menu, with `pks time` over USB serial, or with one of the scripts below.

## USB serial

Commands in this mode:

| Command | Action |
| --- | --- |
| `pks` | Status: docked or not, CPU clock, load, transfers, saving |
| `pks reset` | Cold start, like the reset button of a PocketStation |
| `pks dock`, `pks undock` | In or out of the slot |
| `pks screen` | The LCD as text, and the state of the LED |
| `pks time YYYY-MM-DD HH:MM:SS` | Sets the clock |
| `pks press <a\|r\|l\|d\|u...> [ms]` | Holds buttons for a while (200 ms by default, up to 10000): **A**ction, **R**ight, **L**eft, **D**own, **U**p |

## Host scripts

The scripts in `misc/` need Python 3. On Windows they also need `pip install pyserial`, and `pks_mca.py` needs `pip install pyusb libusb-package`.

- `python3 misc/pks_time.py [port]` sets the clock to the computer's time over USB serial.
- `python3 misc/pks_pad.py [port]` turns the keyboard into a remote pad over USB serial: arrows or WASD for the directions, Enter or E for Action, Esc or Q to quit. Keys only count while the window that started it has the focus.
- `python3 misc/pks_mca.py` talks to the PocketStation through a PS3 Memory Card Adaptor, with the commands a PS1 or PS2 game would send: `led [toggle|on|off|status]`, `time [now|YYYY-MM-DD HH:MM[:SS]|HH:MM[:SS]]` and `transfer show [SECONDS] [--from-pks]` / `transfer hide` for the "data transfer" screen. On Windows the adaptor needs the WinUSB driver (for example installed with Zadig).

## Implementation

[pks.c](../src/pocketstation/pks.c) is a C port of the PocketStation from [Florin9doi's PCSX2 fork](https://github.com/Florin9doi/pcsx2): the ARM7TDMI interpreter and the hardware (LCD, timers, clock, interrupts, flash, memory card port). It runs on Core 1 from RAM, with the 128 KB flash in PSRAM and its 8 KB banks loaded on demand. [pks_bus.c](../src/pocketstation/pks_bus.c) connects it to the memory card port with a PIO program, and [pocketstation.c](../src/pocketstation/pocketstation.c) handles the files, the buttons, the display and saving on Core 0.

`sh tests/pocketstation/run.sh BIOS.bin CARD.mcr` boots the BIOS on the computer, sends it memory card commands the way Core 1 does, sets and reads the clock, and prints the LCD. It needs a BIOS dump, so it does not run in CI. The card file is not changed.
