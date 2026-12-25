#pragma once

/*
 * Game Studio mode: sd2psx emulates the GB cartridge adapter of the Datel
 * "Game Studio" disc in memory card slot 2, with a cartridge from the SD card.
 * No memory card functionality is active in this mode. Needs PSRAM, which
 * holds the cartridge.
 *
 *   /GameStudio/NAME.gb, NAME.gbc   cartridges, up to 4 MB
 *   /GameStudio/NAME.sav            their battery RAM (and clock)
 *   /GameStudio/!Games-to-Go.bin    Datel's 512 KB flash cartridge. Always
 *                                   there, it is empty without the file.
 *   /GameStudio/selected.txt        file name of the last cartridge
 *
 * Core 0 only.
 */

#include <stdbool.h>
#include <stdint.h>

#define GAMESTUDIO_NAME_SIZE 128u
#define GAMESTUDIO_FLASH_NAME "!Games-to-Go.bin"

/* Run mode, see main.c */
void gamestudio_init(void);
bool gamestudio_task(void);
void gamestudio_deinit(void);

bool gamestudio_is_running(void);

/* Exchange the cartridge. Done by the next gamestudio_task(). */
void gamestudio_step(int direction); /* 1 or -1, in alphabetical order */
void gamestudio_select(const char *name);

typedef enum {
    GAMESTUDIO_LOADING,
    GAMESTUDIO_READY,
    GAMESTUDIO_ERROR,
} gamestudio_state_t;

typedef struct {
    gamestudio_state_t state;
    const char *name;        /* file name */
    const char *info;        /* what kind of cartridge it is, or the error */
    uint8_t percent;         /* while loading */
    bool unsaved;
    bool save_failed;
    uint32_t blocks_read, blocks_written, commands, aborted;
} gamestudio_status_t;

void gamestudio_get_status(gamestudio_status_t *status);
