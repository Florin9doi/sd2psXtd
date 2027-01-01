#pragma once

/*
 * PocketStation, Core 1: runs the emulation (pks.c) in real time and connects
 * its serial port to the memory card port through PIO0.
 *
 * The flash image lives in PSRAM at address 0; banks of 8 KB are loaded into
 * the slots given to pks_bus_start() when the CPU touches them. Written
 * sectors go to PSRAM at once and are flagged for Core 0 to save.
 */

#include <stdbool.h>
#include <stdint.h>

#include "pks.h"

#define PKS_SECTORS (PKS_FLASH_SIZE / PKS_SECTOR_SIZE)

typedef struct {
    uint32_t transfers;      /* selections that got at least one /ACK */
    uint32_t bytes;          /* bytes acknowledged */
    uint32_t bank_loads;
    uint32_t mips_x100;      /* emulated instructions per second / 10000 */
    uint32_t load_percent;   /* time Core 1 spends emulating */
    uint32_t active_percent; /* time the console talks to the card */
    uint32_t max_ack_us;     /* longest time from a byte to its /ACK */
    uint32_t max_ack_index;  /* its position in the frame */
    uint32_t max_ack_byte;   /* the byte */
    uint32_t slow_acks;      /* /ACKs later than 100 us */
    int32_t time_result;     /* last clock setting: 1 done, -1 refused, 0 none */
    uint32_t bench_instructions, bench_cycles, bench_us; /* last pks_bus_bench() */
} pks_bus_stats_t;

/* Core 0. Core 1, PIO0 and its state machines must be free. bios: 16 KB,
 * slots: at least 2 buffers of PKS_BANK_SIZE, all stay valid until stop. */
void pks_bus_start(const uint8_t *bios, uint8_t *const *slots, uint32_t slot_count);
void pks_bus_stop(void);

/* Core 0 requests, done by Core 1 soon after */
void pks_bus_set_buttons(uint8_t buttons);
void pks_bus_set_docked(bool docked);
/* 1 in a console (/SEL driven high), 0 pulled out, -1 not known yet */
int pks_bus_plugged(void);
void pks_bus_reset(void);
/* Sets the clock, once the kernel finished its cold start */
void pks_bus_set_time(int year, int month, int day, int hour, int minute, int second);
/* Waits for the last pks_bus_set_time: 1 done, -1 refused by the kernel, 0 timed out */
int pks_bus_wait_time(uint32_t timeout_us);
/* Cold start, then one emulated second as fast as possible (see stats) */
void pks_bus_bench(void);

/* Sectors written since the last call: the flag is cleared, the data is in
 * PSRAM. Returns -1 if there is none. */
int pks_bus_take_dirty(void);
bool pks_bus_has_dirty(void);
/* Core 0: saving the sector failed, try again later */
void pks_bus_mark_dirty(int sector);

void pks_bus_get_stats(pks_bus_stats_t *stats);
