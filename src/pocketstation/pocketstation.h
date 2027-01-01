#pragma once

/*
 * PocketStation mode: sd2psx becomes a PocketStation (SCPH-4000) in the
 * memory card slot. Its own BIOS runs on an emulated ARM7 (pks.c) and answers
 * the console, its LCD is shown on the display. Needs PSRAM, which holds the
 * flash, and the display.
 *
 *   /PocketStation/J110.bin, J061.bin or BIOS.bin   the BIOS (16 KB)
 *   /PocketStation/PocketStation.mcr                its flash, a PS1 memory
 *                                                   card image (created empty)
 *
 * Buttons: tap L/R = Left/Right, hold R = Action, hold R + tap L = Up,
 * hold L + tap R = Down, L alone for 5 s = out of the slot or back in, both
 * for 5-10 s = reset, both for 10 s = leave the mode (see buttons_task()).
 * The mode is kept after a reboot, like Game Studio. No sound. Core 0 only.
 */

#include <stdbool.h>
#include <stdint.h>

#define POCKETSTATION_DIR       "/PocketStation"
#define POCKETSTATION_CARD_PATH POCKETSTATION_DIR "/PocketStation.mcr"

/* Run mode, see main.c */
void pocketstation_init(void);
bool pocketstation_task(void);
void pocketstation_deinit(void);

bool pocketstation_is_running(void);
void pocketstation_reset(void);
void pocketstation_bench(void);
/* False if the date is not valid */
enum {
    PKS_TIME_OK,
    PKS_TIME_INVALID,
    PKS_TIME_NOT_RUNNING,
    PKS_TIME_REFUSED, /* the kernel didn't take the command */
    PKS_TIME_PENDING, /* still queued (the console kept the port busy) */
};
int pocketstation_set_time(int year, int month, int day, int hour, int minute, int second);
void pocketstation_set_docked(bool docked);
/* Holds buttons (PKS_BUTTON_*) for a while, for the serial console */
void pocketstation_press(uint8_t buttons, uint32_t ms);
void pocketstation_print_status(void);

typedef struct {
    const char *error;      /* NULL while it runs */
    bool docked;
    bool led;
    bool lcd_on;
    bool unsaved;
    bool save_failed;
    uint8_t buttons;        /* as sent to the PocketStation */
    uint8_t held;           /* physical buttons: bit 0 L, bit 1 R */
    uint8_t combo;          /* POCKETSTATION_COMBO_*: what letting go does */
    uint32_t screen_version;
    const uint32_t *rows;   /* 32 rows, bit 0 = left pixel, 1 = black */
} pocketstation_status_t;

enum {
    POCKETSTATION_COMBO_NONE,
    POCKETSTATION_COMBO_RESET, /* both held 5-10 s: letting go resets */
};

void pocketstation_get_status(pocketstation_status_t *status);
