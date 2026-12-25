#pragma once

/*
 * Protocol of the Datel Game Studio, a GB cartridge adapter for memory card
 * slot 2 of the PS2. Runs on Core 1, no hardware access (see gs_bus.c and
 * tests/gamestudio).
 *
 * Bytes are bit-reversed on the wire. All values here are the ones before
 * that, the shift direction of the PIO programs does the conversion.
 *
 * A transaction lasts as long as the slot is selected. The first byte is the
 * device, the reply to byte n has to be queued before the host clocks byte n,
 * and queueing it also acknowledges byte n - 1. The host waits for that.
 * Blocks follow in transactions of 100h bytes without a header, their first
 * byte is data already.
 */

#include <stdbool.h>
#include <stdint.h>

#include "gb_cart.h"

#define GS_BLOCK_SIZE 0x100u
/* A transfer of several blocks that is not continued for this long is over,
 * for example because the console was reset. */
#define GS_BLOCK_TIMEOUT_US 2000000u

typedef struct {
    volatile uint32_t commands;
    volatile uint32_t blocks_read;
    volatile uint32_t blocks_written;
    volatile uint32_t aborted; /* incomplete block transfers */
} gs_stats_t;

extern gs_stats_t gs_stats;

void gs_protocol_init(void);
/* cart is NULL if nothing is inserted. Ends a block transfer. */
void gs_protocol_set_cart(gb_cart_t *cart);

/* The slot was selected and byte arrived. Returns false if the byte after it
 * is not for us; otherwise poll gs_protocol_tx(). *flush is set when replies
 * already queued are to be discarded (one is in the shifter by then). */
bool gs_protocol_rx(uint8_t byte, bool *flush);
/* The next reply, false if there is none yet */
bool gs_protocol_tx(uint8_t *value);
/* Time to prepare, while the queue is full */
void gs_protocol_idle(uint32_t now_us);
/* The slot was deselected */
void gs_protocol_end(uint32_t now_us);
/* A block transfer is active: the reply to the first byte is known already */
bool gs_protocol_in_block(void);
