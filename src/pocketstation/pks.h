#pragma once

/*
 * PocketStation (SCPH-4000) hardware: ARM7TDMI, 2 KB RAM, 16 KB BIOS, 128 KB
 * flash (the memory card file), 32x32 LCD, five buttons, timers, RTC and the
 * serial port to the console. The kernel in the BIOS answers the memory card
 * commands itself, byte by byte.
 *
 * Ported from PCSX2 (https://github.com/Florin9doi/pcsx2:
 * SIO/Memcard/PocketStationDevice.cpp, CDVD/Mecha/ARM7.cpp, GPL-3.0+).
 * Reference: psx-spx "Pocketstation".
 *
 * Not emulated: sound (DAC writes are dropped), infrared, data aborts, the
 * garbage of 8 bit reads from flash and BIOS.
 *
 * Platform independent, one instance. The platform supplies the flash banks
 * (pks_set_bank) and is told about written sectors (pks_host_*).
 */

#include <stdbool.h>
#include <stdint.h>

#define PKS_BIOS_SIZE   0x4000u
#define PKS_FLASH_SIZE  0x20000u
#define PKS_BANK_SIZE   0x2000u
#define PKS_NUM_BANKS   (PKS_FLASH_SIZE / PKS_BANK_SIZE)
#define PKS_SECTOR_SIZE 0x80u
#define PKS_RAM_SIZE    0x800u

enum {
    PKS_BUTTON_ACTION = 1u << 0,
    PKS_BUTTON_RIGHT = 1u << 1,
    PKS_BUTTON_LEFT = 1u << 2,
    PKS_BUTTON_DOWN = 1u << 3,
    PKS_BUTTON_UP = 1u << 4,
};

/* Stop reasons of pks_run(), also in pks_events */
enum {
    PKS_EVENT_ACK = 1u << 0,  /* the kernel took the byte, see pks_take_ack() */
    PKS_EVENT_POLL = 1u << 1, /* the kernel reads the status of the serial port */
};

typedef struct {
    uint32_t rows[32]; /* bit 0 = left pixel, 1 = black, turned for the viewer */
    bool on;
    bool led;
} pks_screen_t;

/* Platform: returns the 8 KB of a physical flash bank that is not resident
 * (pks_set_bank), may make others non-resident. Called from pks_run(). */
uint8_t *pks_host_load_bank(uint32_t bank);
/* Platform: a sector (128 bytes) was written, it is already in the bank. */
void pks_host_sector_written(uint32_t sector, const uint8_t *data);

/* bios: 16 KB, must stay valid. Banks start non-resident. */
void pks_init(const uint8_t *bios);
/* Cold start, like the reset button. */
void pks_power_on(void);

/* NULL: not resident. */
void pks_set_bank(uint32_t bank, uint8_t *data);

/* In the slot of the console: supplies power and the serial port. */
void pks_set_docked(bool docked);
void pks_set_buttons(uint8_t buttons);

/* Runs about `cycles` CPU cycles (time passes while halted or idle too).
 * Returns the cycles used. Returns early when an event in `stop_events`
 * happens. */
uint32_t pks_run(uint32_t cycles, uint32_t stop_events);
uint32_t pks_clock_hz(void);
bool pks_is_halted(void);
bool pks_is_idle(void);

/* Serial port, /SEL level from the console. */
void pks_sio_select(bool selected);
/* The kernel read the status since the last byte: it waits for one. */
bool pks_sio_waiting(void);
/* A byte arrived from the console. */
void pks_sio_deliver(uint8_t byte);
bool pks_ack_pending(void);
/* After PKS_EVENT_ACK: the byte the kernel loaded for the next transfer, or
 * -1 if its data output is off. Clears the event. */
int pks_take_ack(void);
bool pks_sio_selected(void);

/* Sets the clock through the kernel (BU command 5Ch FUNC 00h), docking for a
 * moment if needed. Runs the emulation for ~10-310 ms (3 attempts). Call between
 * transfers. Returns false if the kernel didn't take the command. */
bool pks_set_time(int year, int month, int day, int hour, int minute, int second);

/* A whole selection, run synchronously; out may be NULL. Returns the
 * number of bytes acknowledged. */
int pks_sio_transfer(const uint8_t *in, uint8_t *out, int n);
/* CPU cycles since the last power on, saturates */
uint32_t pks_uptime_cycles(void);

void pks_get_screen(pks_screen_t *screen);
/* Changes whenever the LCD or the LED may have changed. */
uint32_t pks_screen_version(void);

/* Statistics */
uint64_t pks_instructions(void);
