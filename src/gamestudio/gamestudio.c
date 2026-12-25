/*
 * Game Studio mode, Core 0: cartridge files, start and stop. The bus runs on
 * Core 1 (gs_bus.c, gs_protocol.c).
 */
#include "gamestudio.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "bigmem.h"
#include "gb_cart.h"
#include "gs_bus.h"
#include "gs_protocol.h"

#include "debug.h"
#include "psram.h"
#include "sd.h"
#include "settings.h"
#include "usb/usb_session.h"
#if WITH_GUI
#include "gui.h"
#include "input.h"
#include "oled.h"
#endif

#include "pico.h"
#include "pico/time.h"

#define DIRECTORY     "/GameStudio"
#define SELECTED_PATH DIRECTORY "/selected.txt"
#define PATH_SIZE     (sizeof(DIRECTORY) + GAMESTUDIO_NAME_SIZE + 8u)

/* The console sees the memory card being removed before the adapter appears */
#define DISCONNECT_MS 500u
/* Save after the last write, if the disc did not disable the RAM */
#define SAVE_QUIET_US (1000u * 1000u)
#define SAVE_RETRY_US (5u * 1000u * 1000u)
/* A clock that ran for this long is saved even if nothing was written */
#define CLOCK_MIN_RUN_S 60u
/* Clock footers have the time of day. There is none here, so new ones start
 * on 2026-01-01. */
#define DEFAULT_FILE_TIME 1767225600u

/* The memory card page cache, not used in this mode */
#define CHUNK_SIZE BIGMEM_CACHE_MIN_BYTES
#define PSRAM_CHUNK 512u

static bool running;
static gb_cart_t cart;
static bool inserted; /* cart belongs to Core 1 */

static char name[GAMESTUDIO_NAME_SIZE];
static char info[40];
static char stored_name[GAMESTUDIO_NAME_SIZE]; /* in selected.txt */
static gamestudio_state_t state;
static bool is_flash;

static char request_name[GAMESTUDIO_NAME_SIZE];
static int request_step;
static bool request_select;

/* Loading */
static int rom_fd = -1;
static uint32_t rom_size, rom_pos;
static uint8_t header[GB_HEADER_SIZE];

/* Saving */
static uint32_t saved_changes, saved_closed;
static uint32_t seen_changes;
static uint32_t change_time, retry_time;
static bool save_failed;
static uint64_t file_time;
static uint32_t insert_time;

/* -------------------------------------------------------- cartridge memory */

void __time_critical_func(gb_mem_read)(uint32_t addr, uint8_t *buf, uint32_t len) {
    psram_read(addr, buf, len);
}

void __time_critical_func(gb_mem_write)(uint32_t addr, const uint8_t *buf, uint32_t len) {
    psram_write(addr, (void *)(uintptr_t)buf, len);
}

uint32_t gb_time_s(void) {
    return (uint32_t)(time_us_64() / 1000000u);
}

static void mem_write_chunk(uint32_t addr, const uint8_t *buf, uint32_t len) {
    /* Short transfers: Core 1 waits for them */
    while (len) {
        const uint32_t run = len < PSRAM_CHUNK ? len : PSRAM_CHUNK;
        gb_mem_write(addr, buf, run);
        addr += run;
        buf += run;
        len -= run;
    }
}

/* ------------------------------------------------------------------- files */

static void make_path(char *path, const char *file, const char *extension) {
    const char *dot = extension ? strrchr(file, '.') : NULL;
    const int len = (int)(dot ? (size_t)(dot - file) : strlen(file));
    snprintf(path, PATH_SIZE, DIRECTORY "/%.*s%s", len, file, extension ? extension : "");
}

static bool is_rom_name(const char *file) {
    const char *dot = strrchr(file, '.');
    return file[0] != '.' && dot && (strcasecmp(dot, ".gb") == 0 || strcasecmp(dot, ".gbc") == 0);
}

static bool read_all(int fd, void *buf, uint32_t len) {
    return sd_read(fd, buf, len) == (int)len;
}

/* The flash cartridge comes first, then the ROMs in alphabetical order. */
static void find_neighbour(const char *current, int direction, char *result) {
    char file[GAMESTUDIO_NAME_SIZE];
    const bool from_flash = strcasecmp(current, GAMESTUDIO_FLASH_NAME) == 0;
    bool found = false;

    strcpy(result, GAMESTUDIO_FLASH_NAME);
    const int dir = sd_open(DIRECTORY, O_RDONLY);
    if (dir < 0)
        return;
    int entry;
    while ((entry = sd_iterate_dir(dir, -1)) >= 0) {
        const bool usable = !sd_is_dir(entry) && sd_get_name(entry, file, sizeof(file)) && is_rom_name(file);
        sd_close(entry);
        if (!usable || (!from_flash && strcasecmp(file, current) * direction <= 0))
            continue;
        if (!found || strcasecmp(file, result) * direction < 0) {
            strcpy(result, file);
            found = true;
        }
    }
    sd_close(dir);
}

static void load_selected_name(void) {
    stored_name[0] = '\0';
    const int fd = sd_open(SELECTED_PATH, O_RDONLY);
    if (fd < 0)
        return;
    const int len = sd_read(fd, stored_name, sizeof(stored_name) - 1u);
    stored_name[len > 0 ? len : 0] = '\0';
    stored_name[strcspn(stored_name, "\r\n")] = '\0';
    sd_close(fd);
}

static void store_selected_name(void) {
    if (strcmp(stored_name, name) == 0)
        return;
    const int fd = sd_open(SELECTED_PATH, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0)
        return;
    if (sd_write(fd, name, strlen(name)) == (int)strlen(name))
        strcpy(stored_name, name);
    sd_close(fd);
}

/* ------------------------------------------------------------------ saving */

static bool has_save(void) {
    return is_flash || cart.battery;
}

static uint32_t change_count(void) {
    return is_flash ? cart.flash_changes : cart.save_changes;
}

static bool is_unsaved(void) {
    return state == GAMESTUDIO_READY && has_save() && change_count() != saved_changes;
}

/* The flash without the erased part at its end: a power of two, at least 32 KB */
static uint32_t flash_image_size(void) {
    uint8_t *page = cache;
    uint32_t end = GB_FLASH_SIZE;
    while (end) {
        gb_cart_read_rom(&cart, end - GB_PAGE_SIZE, page, GB_PAGE_SIZE);
        uint32_t i = 0;
        while (i < GB_PAGE_SIZE && page[i] == 0xFF)
            i++;
        if (i < GB_PAGE_SIZE)
            break;
        end -= GB_PAGE_SIZE;
    }
    uint32_t size = 2u * GB_ROM_BANK_SIZE;
    while (size < end)
        size *= 2u;
    return size;
}

/* RAM or flash */
static void read_save_data(uint32_t pos, uint8_t *buf, uint32_t len) {
    while (len) {
        const uint32_t run = len < GB_PAGE_SIZE ? len : GB_PAGE_SIZE;
        if (is_flash)
            gb_cart_read_rom(&cart, pos, buf, run);
        else
            gb_mem_read(GB_MEM_RAM + pos, buf, run);
        pos += run;
        buf += run;
        len -= run;
    }
}

static bool write_save_file(const char *path) {
    const int fd = sd_open(path, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0)
        return false;

    const uint32_t size = is_flash ? flash_image_size() : cart.ram_size;
    bool ok = true;
    for (uint32_t pos = 0; ok && pos < size;) {
        const uint32_t run = size - pos < CHUNK_SIZE ? size - pos : CHUNK_SIZE;
        read_save_data(pos, cache, run);
        ok = sd_write(fd, cache, run) == (int)run;
        pos += run;
    }
    if (ok && cart.has_clock) {
        uint8_t footer[GB_CLOCK_SAVE_SIZE];
        gb_cart_get_clock(&cart, file_time + (gb_time_s() - insert_time), footer);
        ok = sd_write(fd, footer, sizeof(footer)) == (int)sizeof(footer);
    }
    return sd_close(fd) == 0 && ok;
}

static void save_paths(char *path, char *temp_path) {
    make_path(path, name, is_flash ? NULL : ".sav");
    make_path(temp_path, name, is_flash ? ".new" : ".sav.new");
}

/* Core 1 may write meanwhile. The change is then counted, and saved again. */
static bool write_save(void) {
    char path[PATH_SIZE], temp_path[PATH_SIZE];
    save_paths(path, temp_path);

    saved_closed = cart.ram_closed;
    const uint32_t changes = change_count();
    /* A complete copy of the old or the new save is on the card at any time. */
    const bool ok = write_save_file(temp_path) && (!sd_exists(path) || sd_remove(path) == 0) &&
                    sd_rename(temp_path, path) == 0;
    if (ok)
        saved_changes = changes;
    else
        retry_time = time_us_32();
    save_failed = !ok;
    printf("Game Studio: %s %s\n", ok ? "saved" : "FAILED to save", path);
    return ok;
}

/* Power was lost between removing the old file and renaming the new one */
static void recover_save(void) {
    char path[PATH_SIZE], temp_path[PATH_SIZE];
    save_paths(path, temp_path);
    if (sd_exists(path) || !sd_exists(temp_path))
        return;
    /* The first save ever may have been interrupted as well */
    const uint32_t expected = is_flash ? 2u * GB_ROM_BANK_SIZE
                                       : cart.ram_size + (cart.has_clock ? GB_CLOCK_SAVE_SIZE : 0u);
    const int fd = sd_open(temp_path, O_RDONLY);
    const bool complete = fd >= 0 && (uint32_t)sd_filesize(fd) >= expected;
    if (fd >= 0)
        sd_close(fd);
    if (complete)
        sd_rename(temp_path, path);
}

static void save_task(void) {
    const uint32_t now = time_us_32();
    const uint32_t changes = change_count();
    if (changes != seen_changes) {
        seen_changes = changes;
        change_time = now;
    }
    if (!is_unsaved()) {
        saved_closed = cart.ram_closed;
        return;
    }
    if (save_failed && now - retry_time < SAVE_RETRY_US)
        return;
    if ((!is_flash && cart.ram_closed != saved_closed) || now - change_time >= SAVE_QUIET_US)
        write_save();
}

/* ------------------------------------------------------------- exchanging */

static void fail(const char *reason) {
    if (rom_fd >= 0)
        sd_close(rom_fd);
    rom_fd = -1;
    state = GAMESTUDIO_ERROR;
    snprintf(info, sizeof(info), "%s", reason);
    printf("Game Studio: %s: %s\n", name, reason);
}

static void remove_cart(void) {
    if (inserted && !gs_bus_set_cart(NULL)) {
        /* Does not happen unless Core 1 hangs, but it must not keep the cartridge */
        printf("Game Studio: restarting the bus\n");
        gs_bus_stop();
        gs_bus_start();
    }
    if (inserted) {
        const bool clock_ran = cart.has_clock && gb_time_s() - insert_time >= CLOCK_MIN_RUN_S;
        if (is_unsaved() || clock_ran)
            write_save();
    }
    inserted = false;
    if (rom_fd >= 0)
        sd_close(rom_fd);
    rom_fd = -1;
}

static void load_begin(const char *file) {
    char path[PATH_SIZE];

    remove_cart();
    if (file != name)
        snprintf(name, sizeof(name), "%s", file);
    is_flash = strcasecmp(name, GAMESTUDIO_FLASH_NAME) == 0;
    state = GAMESTUDIO_LOADING;
    info[0] = '\0';
    save_failed = false;
    rom_size = rom_pos = 0;
    memset(header, 0xFF, sizeof(header));

    if (is_flash)
        recover_save();
    make_path(path, name, NULL);
    rom_fd = sd_open(path, O_RDONLY);
    if (rom_fd < 0) {
        /* A new flash cartridge is empty, its file is created by writing. */
        if (!is_flash || sd_exists(path))
            fail("Cannot open file");
        return;
    }
    const uint64_t size = sd_filesize64(rom_fd);
    if (size > (is_flash ? GB_FLASH_SIZE : GB_ROM_MAX_SIZE))
        fail("File is too large");
    else if (!is_flash && size < GB_HEADER_SIZE)
        fail("Not a GB ROM");
    else
        rom_size = (uint32_t)size;
}

/* False if there is a save, but it could not be read. */
static bool load_save(void) {
    char path[PATH_SIZE];

    memset(cache, 0xFF, CHUNK_SIZE);
    for (uint32_t pos = 0; pos < cart.ram_size; pos += CHUNK_SIZE)
        mem_write_chunk(GB_MEM_RAM + pos, cache, cart.ram_size - pos < CHUNK_SIZE ? cart.ram_size - pos : CHUNK_SIZE);
    file_time = DEFAULT_FILE_TIME;
    if (!cart.battery)
        return true;

    recover_save();
    make_path(path, name, ".sav");
    if (!sd_exists(path))
        return true;
    const int fd = sd_open(path, O_RDONLY);
    if (fd < 0)
        return false;
    const uint32_t size = (uint32_t)sd_filesize(fd);
    const uint32_t ram = size < cart.ram_size ? size : cart.ram_size;
    bool ok = true;
    for (uint32_t pos = 0; ok && pos < ram;) {
        const uint32_t run = ram - pos < CHUNK_SIZE ? ram - pos : CHUNK_SIZE;
        ok = read_all(fd, cache, run);
        mem_write_chunk(GB_MEM_RAM + pos, cache, run);
        pos += run;
    }
    uint32_t footer = size - ram;
    if (footer > GB_CLOCK_SAVE_SIZE)
        footer = GB_CLOCK_SAVE_SIZE;
    if (ok && cart.has_clock && footer >= GB_CLOCK_SAVE_SIZE - 4u) {
        ok = read_all(fd, cache, footer);
        gb_cart_set_clock(&cart, cache, footer);
        file_time = 0;
        for (uint32_t i = 40; i < footer; i++)
            file_time |= (uint64_t)cache[i] << ((i - 40u) * 8u);
    }
    sd_close(fd);
    return ok;
}

static void load_end(void) {
    if (rom_fd >= 0)
        sd_close(rom_fd);
    rom_fd = -1;

    gb_cart_insert(&cart, header, is_flash ? GB_FLASH_SIZE : rom_size, is_flash);
    if (!load_save()) {
        fail("Cannot read save");
        return;
    }
    insert_time = gb_time_s();
    saved_changes = seen_changes = change_count();
    saved_closed = cart.ram_closed;

    const char *const extra = cart.has_clock ? "+Clock" : cart.battery ? "+Save" : "";
    const uint32_t kb = (cart.rom_size + 1023u) / 1024u;
    snprintf(info, sizeof(info), "%s %lu%s%s", is_flash ? "Flash" : gb_mapper_name(cart.mapper),
             (unsigned long)(kb >= 1024u ? kb / 1024u : kb), kb >= 1024u ? "MB" : "KB", extra);

    state = GAMESTUDIO_READY;
    inserted = true;
    if (!gs_bus_set_cart(&cart)) {
        inserted = false;
        fail("Bus error");
        return;
    }
    printf("Game Studio: inserted %s (%s)\n", name, info);
    store_selected_name();
}

static void load_task(void) {
    if (rom_pos < (is_flash ? GB_FLASH_SIZE : rom_size)) {
        uint32_t run = CHUNK_SIZE;
        if (rom_pos < rom_size) {
            if (run > rom_size - rom_pos)
                run = rom_size - rom_pos;
            if (!read_all(rom_fd, cache, run)) {
                fail("Cannot read file");
                return;
            }
        } else { /* the erased part of the flash */
            if (run > GB_FLASH_SIZE - rom_pos)
                run = GB_FLASH_SIZE - rom_pos;
            memset(cache, 0xFF, run);
        }
        if (rom_pos == 0)
            memcpy(header, cache, run < sizeof(header) ? run : sizeof(header));
        mem_write_chunk(GB_MEM_ROM + rom_pos, cache, run);
        rom_pos += run;
        return;
    }
    load_end();
}

static void request_task(void) {
    if (request_select) {
        request_select = false;
        request_step = 0;
        load_begin(request_name);
    } else if (request_step) {
        const int direction = request_step;
        request_step = 0;
        find_neighbour(name, direction, request_name);
        /* Reload after an error, the file may be back */
        if (strcasecmp(request_name, name) != 0 || state == GAMESTUDIO_ERROR)
            load_begin(request_name);
    }
}

/* --------------------------------------------------------------- interface */

bool gamestudio_is_running(void) {
    return running;
}

void gamestudio_step(int direction) {
    request_step = direction;
}

void gamestudio_select(const char *file) {
    snprintf(request_name, sizeof(request_name), "%s", file);
    request_select = true;
}

void gamestudio_get_status(gamestudio_status_t *status) {
    const uint32_t total = is_flash ? GB_FLASH_SIZE : rom_size;
    *status = (gamestudio_status_t){
        .state = state,
        .name = name,
        .info = info,
        .percent = (uint8_t)(total ? rom_pos / 1024u * 100u / (total / 1024u + 1u) : 0u),
        .unsaved = is_unsaved(),
        .save_failed = save_failed,
        .blocks_read = gs_stats.blocks_read,
        .blocks_written = gs_stats.blocks_written,
        .commands = gs_stats.commands,
        .aborted = gs_stats.aborted,
    };
}

#if WITH_GUI
static void update_display(void) {
    gamestudio_status_t status;
    gamestudio_get_status(&status);
    gui_gamestudio_status(&status);
}
#endif

void gamestudio_init(void) {
#if WITH_GUI
    gui_init();
#endif
    if (!sd_is_initialized()) {
        puts("Game Studio: no SD card");
        return;
    }
    settings_save_gamestudio(); /* flash write, before Core 1 runs */
    sd_mkdir(DIRECTORY);
    sleep_ms(DISCONNECT_MS);

    inserted = false;
    request_select = false;
    request_step = 0;
    running = true;
    gs_bus_start();

    load_selected_name();
    if (stored_name[0]) {
        load_begin(stored_name);
    } else {
        char first[GAMESTUDIO_NAME_SIZE];
        find_neighbour(GAMESTUDIO_FLASH_NAME, 1, first);
        load_begin(first);
    }
#if WITH_GUI
    update_display();
    gui_gamestudio(true);
#endif
}

bool gamestudio_task(void) {
    if (!running) {
        settings_set_gamestudio(false);
        return false;
    }
#if WITH_GUI
    update_display();
    input_task();
    gui_task();
    oled_task();
#endif
    if (!settings_get_gamestudio() || settings_get_usb_mode(true) != USB_MODE_UART)
        return false;

    request_task();
    if (state == GAMESTUDIO_LOADING)
        load_task();
    else if (state == GAMESTUDIO_READY)
        save_task();
    usb_session_set_reset_blocked(is_unsaved());
    return true;
}

void gamestudio_deinit(void) {
    if (running) {
        remove_cart();
        gs_bus_stop();
        running = false;
        sleep_ms(DISCONNECT_MS);
    }
    settings_save_gamestudio();
    usb_session_set_reset_blocked(false);
#if WITH_GUI
    gui_gamestudio(false);
#endif
}
