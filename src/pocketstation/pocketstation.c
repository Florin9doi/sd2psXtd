/*
 * PocketStation mode, Core 0: files, memory, buttons, display and saving.
 * The emulation and the memory card port run on Core 1 (pks_bus.c).
 */
#include "pocketstation.h"

#include <malloc.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "bigmem.h"
#include "pks.h"
#include "pks_bus.h"

#include "debug.h"
#include "psram.h"
#include "ps1/ps1_empty_card.h"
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

/* The console sees the memory card being removed before the PocketStation */
#define DISCONNECT_MS 500u
/* Written sectors are saved after this long without a new one */
#define SAVE_QUIET_US (300u * 1000u)
#define SAVE_RETRY_US (5u * 1000u * 1000u)

/* Buttons, see buttons_task() */
#define DEBOUNCE_US     (20u * 1000u)
#define HOLD_US         (400u * 1000u)         /* longer than a tap */
#define TAP_PULSE_US    (150u * 1000u)         /* shortest press sent */
#define DOCK_HOLD_US    (5000u * 1000u)        /* L alone: in or out of the slot */
#define RESET_HOLD_US   (5000u * 1000u)        /* both: reset when let go before EXIT_HOLD_US */
#define EXIT_HOLD_US    (10000u * 1000u)       /* both: leave the mode */

/* Bank slots from the heap; this much heap stays free */
#define HEAP_SLOTS_MAX  4u
#define HEAP_RESERVE    (12u * 1024u)
#define MAX_SLOTS       12u

static bool running;
static const char *error;
static uint8_t *bios;
static uint8_t *slots[MAX_SLOTS];
static uint32_t slot_count;
static bool slot_from_heap[MAX_SLOTS];
static int card_fd = -1;
static bool docked = true;

/* Saving */
static uint32_t last_dirty_time, retry_time;
static bool save_failed;
static bool pending_dirty;

/* Buttons: [0] = L, [1] = R */
typedef struct {
    bool raw, state;
    uint32_t change_time;
    uint32_t press_time;
    bool ignored;   /* woke the display up */
    bool alone;     /* the other button stayed up during this press */
    bool long_done; /* the long press did something: no tap */
    bool chord_tap; /* pressed while the other one is held: Up (L) or Down (R) */
    uint32_t pulse_until;
    uint8_t pulse;  /* sent until pulse_until */
} button_t;
static button_t buttons[2];
static bool chord;          /* both went down, until both are up */
static bool chord_used;     /* a tap in the chord: no reset or exit */
static bool both_held;      /* both held since the start of the chord */
static uint32_t both_since;
static uint8_t combo;       /* POCKETSTATION_COMBO_* */
static uint8_t pks_buttons;
/* From the serial console */
static uint8_t serial_buttons;
static uint32_t serial_until;

static pks_screen_t screen;
static uint32_t screen_version;

/* ----------------------------------------------------------------- memory */

static void free_memory(void) {
    for (uint32_t i = 0; i < slot_count; i++) {
        if (slot_from_heap[i])
            free(slots[i]);
        slots[i] = NULL;
        slot_from_heap[i] = false;
    }
    slot_count = 0;
    free(bios);
    bios = NULL;
}

static void add_region(uint8_t *start, size_t size) {
    uint8_t *p = (uint8_t *)(((uintptr_t)start + 3u) & ~(uintptr_t)3u);
    size -= (size_t)(p - start);
    while (size >= PKS_BANK_SIZE && slot_count < MAX_SLOTS) {
        slots[slot_count++] = p;
        p += PKS_BANK_SIZE;
        size -= PKS_BANK_SIZE;
    }
}

/* malloc() of the SDK panics when the heap is exhausted: what is left
 * between the heap and the stack, plus the free blocks in the heap. */
static size_t heap_free(void) {
    extern char __StackLimit;
    const char *top = sbrk(0);
    return (size_t)(&__StackLimit - top) + (size_t)mallinfo().fordblks;
}

/* The card buffers of the PS1/PS2 modes are not used in this mode. */
static bool alloc_memory(void) {
    /* Allocation overhead and fragmentation */
    const size_t chunk = PKS_BANK_SIZE + 64u;
    if (heap_free() < PKS_BIOS_SIZE + 64u + HEAP_RESERVE)
        return false;
    bios = malloc(PKS_BIOS_SIZE);
    add_region((uint8_t *)&bigmem, sizeof(bigmem));
    add_region(cache, BIGMEM_CACHE_MIN_BYTES);
    for (uint32_t i = 0; i < HEAP_SLOTS_MAX && slot_count < MAX_SLOTS; i++) {
        /* keep some heap for the rest of the firmware */
        if (heap_free() < chunk + HEAP_RESERVE)
            break;
        slot_from_heap[slot_count] = true;
        slots[slot_count++] = malloc(PKS_BANK_SIZE);
    }
    printf("PocketStation: %lu bank slots, %lu bytes of heap left\n", (unsigned long)slot_count,
           (unsigned long)heap_free());
    return slot_count >= 2;
}

/* ------------------------------------------------------------------ files */

static bool load_bios(void) {
    static const char *const names[] = {"J110.bin", "J061.bin", "BIOS.bin"};
    char path[64];
    for (uint32_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        snprintf(path, sizeof(path), POCKETSTATION_DIR "/%s", names[i]);
        const int fd = sd_open(path, O_RDONLY);
        if (fd < 0)
            continue;
        const bool ok = sd_filesize(fd) == (int)PKS_BIOS_SIZE && sd_read(fd, bios, PKS_BIOS_SIZE) == (int)PKS_BIOS_SIZE;
        sd_close(fd);
        if (ok) {
            printf("PocketStation: BIOS %s\n", path);
            return true;
        }
    }
    return false;
}

/* The flash goes to PSRAM through a bank slot, not in use yet. */
static bool load_card(void) {
    uint8_t *buf = slots[0];
    card_fd = sd_open(POCKETSTATION_CARD_PATH, O_RDWR);
    if (card_fd < 0) {
        card_fd = sd_open(POCKETSTATION_CARD_PATH, O_RDWR | O_CREAT);
        if (card_fd < 0)
            return false;
        printf("PocketStation: creating %s\n", POCKETSTATION_CARD_PATH);
        for (uint32_t pos = 0; pos < PKS_FLASH_SIZE; pos += PKS_BANK_SIZE) {
            memset(buf, 0xFF, PKS_BANK_SIZE);
            if (pos < sizeof(ps1_empty_card))
                memcpy(buf, &ps1_empty_card[pos], PKS_BANK_SIZE);
            if (sd_write(card_fd, buf, PKS_BANK_SIZE) != (int)PKS_BANK_SIZE)
                return false;
        }
        sd_flush(card_fd);
        sd_seek(card_fd, 0, SEEK_SET);
    }
    if (sd_filesize(card_fd) != (int)PKS_FLASH_SIZE)
        return false;
    for (uint32_t pos = 0; pos < PKS_FLASH_SIZE; pos += PKS_BANK_SIZE) {
        if (sd_read(card_fd, buf, PKS_BANK_SIZE) != (int)PKS_BANK_SIZE)
            return false;
        psram_write(pos, buf, PKS_BANK_SIZE);
    }
    return true;
}

static void save_task(void) {
    const uint32_t now = time_us_32();
    if (pks_bus_has_dirty()) {
        if (!pending_dirty)
            last_dirty_time = now;
        pending_dirty = true;
    }
    if (!pending_dirty || now - last_dirty_time < SAVE_QUIET_US)
        return;
    if (save_failed && now - retry_time < SAVE_RETRY_US)
        return;

    uint8_t data[PKS_SECTOR_SIZE];
    bool ok = card_fd >= 0;
    int sector;
    while (ok && (sector = pks_bus_take_dirty()) >= 0) {
        psram_read((uint32_t)sector * PKS_SECTOR_SIZE, data, PKS_SECTOR_SIZE);
        ok = sd_seek(card_fd, sector * (int)PKS_SECTOR_SIZE, SEEK_SET) == 0 &&
             sd_write(card_fd, data, PKS_SECTOR_SIZE) == (int)PKS_SECTOR_SIZE;
        if (!ok)
            pks_bus_mark_dirty(sector);
    }
    if (ok) {
        sd_flush(card_fd);
        pending_dirty = false;
        if (save_failed)
            printf("PocketStation: saved\n");
        save_failed = false;
    } else {
        if (!save_failed)
            printf("PocketStation: SAVE FAILED\n");
        save_failed = true;
        retry_time = now;
    }
}

/* ---------------------------------------------------------------- buttons */

#if WITH_GUI
/*
 *   tap L / tap R                     Left / Right
 *   hold R                            Action, while held
 *   hold R, tap L (again and again)   Up
 *   hold L, tap R (again and again)   Down
 *   hold L alone for 5 s              out of the slot or back in
 *   hold both for 5-10 s, let go      reset
 *   hold both for 10 s                leave the mode (also on the error screen)
 * Both going down starts a chord: from then on, until both are up, a press
 * of one button while the other is held is Up or Down. A press that wakes
 * the display up does nothing else.
 */
static void buttons_task(void) {
    const uint32_t now = time_us_32();
    uint8_t out = 0;

    for (int i = 0; i < 2; i++) {
        button_t *b = &buttons[i];
        button_t *other = &buttons[i ^ 1];
        const bool raw = input_is_down_raw(i) != 0;
        if (raw != b->raw) {
            b->raw = raw;
            b->change_time = now;
        }
        if (b->raw == b->state || now - b->change_time < DEBOUNCE_US)
            continue;
        b->state = b->raw;
        if (b->state) {
            b->press_time = now;
            b->long_done = b->chord_tap = false;
            b->ignored = !oled_is_powered_on();
            oled_update_last_action_time();
            if (b->ignored)
                continue;
            const bool other_down = other->state && !other->ignored;
            b->alone = !other_down;
            if (other_down) {
                other->alone = false;
                if (!chord) {
                    chord = true;
                    chord_used = false;
                    both_held = true;
                    both_since = now;
                } else {
                    chord_used = true;
                    b->chord_tap = true;
                    b->pulse = i == 0 ? PKS_BUTTON_UP : PKS_BUTTON_DOWN;
                    b->pulse_until = now + TAP_PULSE_US;
                }
            }
        } else {
            if (both_held) {
                /* The first one let go ends the long press of both */
                if (running && !chord_used && now - both_since >= RESET_HOLD_US)
                    pocketstation_reset();
                both_held = false;
            }
            if (!b->ignored && !chord && b->alone && !b->long_done && now - b->press_time < HOLD_US) {
                b->pulse = i == 0 ? PKS_BUTTON_LEFT : PKS_BUTTON_RIGHT;
                b->pulse_until = now + TAP_PULSE_US;
            }
            b->chord_tap = false;
            if (!other->state)
                chord = false;
        }
    }

    combo = POCKETSTATION_COMBO_NONE;
    if (both_held && !chord_used) {
        const uint32_t held = now - both_since;
        if (held >= EXIT_HOLD_US) {
            both_held = false;
            chord_used = true; /* nothing more until both are up */
            printf("PocketStation: leaving\n");
            settings_set_pocketstation(false);
        } else if (held >= RESET_HOLD_US && running) {
            combo = POCKETSTATION_COMBO_RESET;
        }
    }
    if (!running) {
        input_flush();
        return;
    }

    button_t *l = &buttons[0], *r = &buttons[1];
    if (l->state && !l->ignored && l->alone && !l->long_done && now - l->press_time >= DOCK_HOLD_US) {
        l->long_done = true;
        pocketstation_set_docked(!docked);
    }
    if (r->state && !r->ignored && r->alone && now - r->press_time >= HOLD_US) {
        r->long_done = true;
        out |= PKS_BUTTON_ACTION;
    }
    for (int i = 0; i < 2; i++) {
        button_t *b = &buttons[i];
        if (b->state && b->chord_tap)
            out |= i == 0 ? PKS_BUTTON_UP : PKS_BUTTON_DOWN;
        if ((int32_t)(b->pulse_until - now) > 0)
            out |= b->pulse;
    }
    if (serial_buttons && (int32_t)(serial_until - now) > 0)
        out |= serial_buttons;
    else
        serial_buttons = 0;

    if (out != pks_buttons) {
        pks_buttons = out;
        pks_bus_set_buttons(out);
    }
    input_flush();
}
#endif

/* --------------------------------------------------------------- interface */

bool pocketstation_is_running(void) {
    return running;
}

int pocketstation_set_time(int year, int month, int day, int hour, int minute, int second) {
    static const uint8_t days[12] = {31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (year < 1900 || year > 2099 || month < 1 || month > 12 || day < 1 || day > days[month - 1] || hour < 0 ||
        hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59)
        return PKS_TIME_INVALID;
    if (!running)
        return PKS_TIME_NOT_RUNNING;
    pks_bus_set_time(year, month, day, hour, minute, second);
    /* Applied after the first second of a cold start, between transfers */
    switch (pks_bus_wait_time(2000000u)) {
        case 1: return PKS_TIME_OK;
        case -1: return PKS_TIME_REFUSED;
        default: return PKS_TIME_PENDING;
    }
}

void pocketstation_bench(void) {
    if (running)
        pks_bus_bench();
}

void pocketstation_reset(void) {
    if (running)
        pks_bus_reset();
}

void pocketstation_press(uint8_t buttons_mask, uint32_t ms) {
    serial_until = time_us_32() + ms * 1000u;
    serial_buttons = buttons_mask & 0x1Fu;
}

void pocketstation_set_docked(bool value) {
    docked = value;
    if (running)
        pks_bus_set_docked(value);
    printf("PocketStation: %s\n", value ? "in the slot" : "out of the slot");
}

void pocketstation_get_status(pocketstation_status_t *status) {
    if (running && pks_screen_version() != screen_version) {
        screen_version = pks_screen_version();
        pks_get_screen(&screen); /* Core 1 may be drawing: a torn frame at worst */
    }
    *status = (pocketstation_status_t){
        .error = error,
        .docked = docked,
        .led = screen.led,
        .lcd_on = screen.on,
        .unsaved = pending_dirty,
        .save_failed = save_failed,
        .buttons = pks_buttons,
        .held = (uint8_t)((buttons[0].state ? 1u : 0u) | (buttons[1].state ? 2u : 0u)),
        .combo = combo,
        .screen_version = screen_version,
        .rows = screen.rows,
    };
}

void pocketstation_print_status(void) {
    if (!running) {
        printf("PocketStation: %s\n", error ? error : "not running");
        return;
    }
    pks_bus_stats_t st;
    pks_bus_get_stats(&st);
    printf("PocketStation: slowest /ACK %lu us (byte %lu = %02lX), %lu over 100 us\n", (unsigned long)st.max_ack_us,
           (unsigned long)st.max_ack_index, (unsigned long)st.max_ack_byte, (unsigned long)st.slow_acks);
    if (st.bench_us)
        printf("PocketStation bench: %lu instructions, %lu cycles in %lu us\n", (unsigned long)st.bench_instructions,
               (unsigned long)st.bench_cycles, (unsigned long)st.bench_us);
    printf("PocketStation: %s, clock %lu Hz, %lu.%02lu MIPS, load %lu%% (%lu%% selected), %lu bank loads, %lu transfers, %lu bytes%s\n",
           docked ? "docked" : "undocked", (unsigned long)pks_clock_hz(), (unsigned long)(st.mips_x100 / 100u),
           (unsigned long)(st.mips_x100 % 100u), (unsigned long)st.load_percent, (unsigned long)st.active_percent, (unsigned long)st.bank_loads,
           (unsigned long)st.transfers, (unsigned long)st.bytes,
           save_failed ? ", SAVE FAILED" : pending_dirty ? ", unsaved" : "");
}

#if WITH_GUI
static void update_display(void) {
    pocketstation_status_t status;
    pocketstation_get_status(&status);
    gui_pocketstation_status(&status);
}
#endif

static void fail(const char *message) {
    error = message;
    printf("PocketStation: %s\n", message);
}

void pocketstation_init(void) {
#if WITH_GUI
    gui_init();
#endif
    settings_save_pocketstation(); /* flash write, before Core 1 runs */
    error = NULL;
    running = false;
    save_failed = pending_dirty = false;
    memset(buttons, 0, sizeof(buttons));
    chord = chord_used = false;
    both_held = false;
    combo = POCKETSTATION_COMBO_NONE;
    pks_buttons = 0;
    serial_buttons = 0;
    docked = true;
    memset(&screen, 0, sizeof(screen));
    screen_version = 0;

    if (!sd_is_initialized()) {
        fail("No SD card");
    } else if (!alloc_memory()) {
        fail("No memory");
    } else {
        sd_mkdir(POCKETSTATION_DIR);
        if (!load_bios())
            fail("No BIOS");
        else if (!load_card())
            fail("Card error");
    }
#if WITH_GUI
    update_display();
    gui_pocketstation(true);
#endif
    if (error) {
        if (card_fd >= 0)
            sd_close(card_fd);
        card_fd = -1;
        free_memory();
        return;
    }

    sleep_ms(DISCONNECT_MS);
    running = true;
    pks_bus_start(bios, slots, slot_count);
}

/* Docks and undocks with the card going in or out of a console. A manual
 * setting stays until the next change. */
static void dock_task(void) {
    static int shown = -1;
    if (!running) {
        shown = -1;
        return;
    }
    const int p = pks_bus_plugged();
    if (p >= 0 && p != shown) {
        shown = p;
        if (docked != (p != 0))
            pocketstation_set_docked(p != 0);
    }
}

bool pocketstation_task(void) {
    dock_task();
#if WITH_GUI
    input_task(); /* debounce state for the display wake-up */
    buttons_task(); /* on the error screen too, to leave */
    update_display();
    gui_task();
    oled_task();
#endif
    if (!settings_get_pocketstation() || settings_get_usb_mode(true) != USB_MODE_UART)
        return false;
    if (running)
        save_task();
    usb_session_set_reset_blocked(pending_dirty);
    return true;
}

void pocketstation_deinit(void) {
    if (running) {
        pks_bus_stop();
        running = false;
        last_dirty_time = time_us_32() - SAVE_QUIET_US;
        save_failed = false;
        save_task();
        sleep_ms(DISCONNECT_MS);
    }
    if (card_fd >= 0)
        sd_close(card_fd);
    card_fd = -1;
    free_memory();
    settings_save_pocketstation();
    usb_session_set_reset_blocked(false);
#if WITH_GUI
    gui_pocketstation(false);
#endif
}
