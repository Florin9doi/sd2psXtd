#include "gs_protocol.h"

#include <string.h>

#include "pico.h"

#define DEVICE_CARTRIDGE 0x41u
#define DEVICE_DATEL     0x75u /* answered by all Datel devices for this slot */

enum {
    CMD_SET_ADDRESS = 0x00,  /* address (16 bit, low byte first) */
    CMD_READ_BYTE = 0x01,    /* address, the answer is in the last byte */
    CMD_WRITE_BYTE = 0x02,   /* address, value */
    CMD_READ_100 = 0x05,
    CMD_READ_2000 = 0x06,
    CMD_READ_4000 = 0x07,
    CMD_WRITE_100 = 0x0A,
    CMD_GET_VERSION = 0x0F,
    CMD_FLASH_GET_ID = 0x11,
    CMD_FLASH_ERASE = 0x12,
    CMD_FLASH_SET_BANK = 0x13, /* bank */
    CMD_FLASH_PROGRAM_4000 = 0x14,
};

/* Not reversed by the disc, so reversed here */
#define DATEL_GET_NAME   0x80u /* 01h */
#define DATEL_MAX_MEMORY 0x20u /* 04h */

typedef enum { PHASE_COMMAND, PHASE_READ, PHASE_WRITE, PHASE_PROGRAM } phase_t;

gs_stats_t gs_stats;

static struct {
    gb_cart_t *cart;
    /* Registers of the adapter, they survive an aborted transfer */
    uint16_t address;
    uint8_t flash_bank;

    phase_t phase;
    uint32_t remaining;   /* bytes of the block transfer, current block included */
    uint32_t program_pos;
    uint32_t last_us;     /* end of the last transaction */

    /* Transaction */
    uint8_t device;       /* 0 if it is not for us */
    uint32_t rx_count, tx_count;
    uint8_t cmd[5];       /* the first bytes of a command */
    uint8_t read_byte;

    /* Reading: block being sent, and the one after it once next_loaded.
     * Writing: block being received, and the one before it until it was
     * stored. The slot can be selected again before that is done. */
    uint8_t buf[2][GS_BLOCK_SIZE];
    uint8_t current;
    bool loaded, next_loaded;
    phase_t store;        /* PHASE_WRITE or PHASE_PROGRAM: buf[current ^ 1] */
    uint32_t store_pos;
} gs;

static const uint8_t datel_name[] = "d3Dongle";
#define DATEL_NAME_LEN (sizeof(datel_name) - 1u)
#define DATEL_NAME_POS 6u /* length and name, padded to 80h bytes */
#define DATEL_SUM_POS  (DATEL_NAME_POS + 0x80u)

void gs_protocol_init(void) {
    memset(&gs, 0, sizeof(gs));
    memset(&gs_stats, 0, sizeof(gs_stats));
}

static void __time_critical_func(end_blocks)(void) {
    if (gs.phase != PHASE_COMMAND && gs.remaining)
        gs_stats.aborted = gs_stats.aborted + 1u;
    gs.phase = PHASE_COMMAND;
    gs.remaining = 0;
    gs.loaded = gs.next_loaded = false;
}

static void __time_critical_func(store_block)(void) {
    const phase_t kind = gs.store;
    if (kind == PHASE_COMMAND)
        return;
    gs.store = PHASE_COMMAND;
    if (!gs.cart)
        return;
    if (kind == PHASE_WRITE)
        gb_cart_write(gs.cart, (uint16_t)gs.store_pos, gs.buf[gs.current ^ 1u], GS_BLOCK_SIZE);
    else
        gb_cart_program_flash(gs.cart, gs.store_pos, gs.buf[gs.current ^ 1u], GS_BLOCK_SIZE);
}

void __time_critical_func(gs_protocol_set_cart)(gb_cart_t *cart) {
    store_block();
    end_blocks();
    gs.cart = cart;
}

bool __time_critical_func(gs_protocol_in_block)(void) {
    return gs.phase != PHASE_COMMAND;
}

static void __time_critical_func(load_block)(uint8_t index, uint16_t address) {
    if (gs.cart)
        gb_cart_read(gs.cart, address, gs.buf[index], GS_BLOCK_SIZE);
    else
        memset(gs.buf[index], 0xFF, GS_BLOCK_SIZE);
}

static inline bool is_block_read(uint8_t command) {
    return command >= CMD_READ_100 && command <= CMD_READ_4000;
}

/* ----------------------------------------------------------------- receive */

bool __time_critical_func(gs_protocol_rx)(uint8_t byte, bool *flush) {
    const uint32_t index = gs.rx_count++;
    *flush = false;

    if (index == 0) {
        gs.tx_count = gs.tx_count ? gs.tx_count : 1u;
        if (gs.phase == PHASE_READ && byte != 0xFF) {
            /* The disc sends FFh while it reads. This is a new command, sent
             * without reading the block to its end. */
            end_blocks();
            gs.tx_count = 2;
            *flush = true;
        }
        if (gs.phase == PHASE_COMMAND) {
            gs.device = byte == DEVICE_CARTRIDGE || byte == DEVICE_DATEL ? byte : 0;
            gs.read_byte = 0xFF;
        }
    }

    if (gs.phase != PHASE_COMMAND) {
        if (gs.phase != PHASE_READ && index < GS_BLOCK_SIZE)
            gs.buf[gs.current][index] = byte;
        return true;
    }

    if (!gs.device)
        return false;
    if (index < sizeof(gs.cmd))
        gs.cmd[index] = byte;
    if (gs.device == DEVICE_CARTRIDGE) {
        if (index == 1 && is_block_read(byte)) {
            /* The host is about to deselect, use the time */
            store_block();
            load_block(gs.current, gs.address);
            gs.loaded = true;
        } else if (index == 3 && gs.cmd[1] == CMD_READ_BYTE && gs.cart) {
            store_block();
            gb_cart_read(gs.cart, (uint16_t)(gs.cmd[2] | (gs.cmd[3] << 8)), &gs.read_byte, 1);
        }
    }
    return true;
}

/* ------------------------------------------------------------------- reply */

static uint8_t __time_critical_func(datel_reply)(uint32_t index) {
    if (index < 4) /* the type is not known yet */
        return 0;
    if (gs.cmd[3] == DATEL_MAX_MEMORY) /* the expected answer is not known */
        return 0x32;
    if (gs.cmd[3] != DATEL_GET_NAME)
        return 0xFF;
    if (index == DATEL_NAME_POS)
        return DATEL_NAME_LEN;
    if (index > DATEL_NAME_POS && index <= DATEL_NAME_POS + DATEL_NAME_LEN)
        return datel_name[index - DATEL_NAME_POS - 1u];
    if (index == DATEL_SUM_POS) {
        uint8_t sum = DATEL_NAME_LEN;
        for (uint32_t i = 0; i < DATEL_NAME_LEN; i++)
            sum = (uint8_t)(sum + datel_name[i]);
        return sum;
    }
    return 0;
}

static uint8_t __time_critical_func(cart_reply)(uint32_t index) {
    const uint8_t command = gs.cmd[1];
    if (index < 2)
        return 0xFF;
    if (command == CMD_READ_BYTE && index == 4)
        return gs.read_byte;
    if (command == CMD_GET_VERSION && index <= 6) {
        /* The disc only checks for the text, the number after it is made up. */
        if (index == 2) return 'G';
        if (index == 3) return 'B';
        if (index == 4) return 'R';
        return 0;
    }
    if (command == CMD_FLASH_GET_ID && index <= 3) {
        if (!gs.cart || !gs.cart->flash)
            return 0;
        return (uint8_t)(index == 2 ? GB_FLASH_ID >> 8 : GB_FLASH_ID);
    }
    return 0xFF;
}

bool __time_critical_func(gs_protocol_tx)(uint8_t *value) {
    const uint32_t index = gs.tx_count;
    if (gs.phase != PHASE_COMMAND) {
        if (index >= GS_BLOCK_SIZE)
            return false;
        *value = gs.phase == PHASE_READ ? gs.buf[gs.current][index] : 0xFF;
    } else {
        /* The device answers after it was addressed, and one byte ahead */
        if (!gs.device || !gs.rx_count || index > gs.rx_count)
            return false;
        *value = gs.device == DEVICE_DATEL ? datel_reply(index) : cart_reply(index);
    }
    gs.tx_count = index + 1u;
    return true;
}

/* ------------------------------------------------------------- transaction */

void __time_critical_func(gs_protocol_idle)(uint32_t now_us) {
    store_block();
    if (gs.phase == PHASE_COMMAND)
        return;
    if (gs.rx_count == 0) {
        if (now_us - gs.last_us > GS_BLOCK_TIMEOUT_US)
            end_blocks();
    } else if (gs.phase == PHASE_READ && !gs.next_loaded && gs.remaining > GS_BLOCK_SIZE) {
        load_block(gs.current ^ 1u, (uint16_t)(gs.address + GS_BLOCK_SIZE));
        gs.next_loaded = true;
    }
}

static void __time_critical_func(start_blocks)(phase_t phase, uint32_t size) {
    gs.phase = phase;
    gs.remaining = size;
    gs.next_loaded = false;
}

static void __time_critical_func(run_command)(void) {
    const uint32_t len = gs.rx_count;
    const uint8_t command = gs.cmd[1];
    const uint16_t address = (uint16_t)(gs.cmd[2] | (gs.cmd[3] << 8));

    if (gs.device != DEVICE_CARTRIDGE || len < 2)
        return;
    gs_stats.commands = gs_stats.commands + 1u;
    store_block();

    if (is_block_read(command)) {
        start_blocks(PHASE_READ, command == CMD_READ_100 ? 0x100u : command == CMD_READ_2000 ? 0x2000u : 0x4000u);
    } else if (command == CMD_WRITE_100) {
        start_blocks(PHASE_WRITE, 0x100);
    } else if (command == CMD_FLASH_PROGRAM_4000) {
        start_blocks(PHASE_PROGRAM, 0x4000);
        if (gs.cart)
            gs.program_pos = gb_cart_flash_pos(gs.cart, gs.flash_bank, gs.address);
    } else if (command == CMD_SET_ADDRESS && len >= 4) {
        gs.address = address;
    } else if (command == CMD_WRITE_BYTE && len >= 5) {
        if (gs.cart)
            gb_cart_write(gs.cart, address, &gs.cmd[4], 1);
    } else if (command == CMD_FLASH_ERASE) {
        if (gs.cart)
            gb_cart_erase_flash(gs.cart);
    } else if (command == CMD_FLASH_SET_BANK && len >= 3) {
        gs.flash_bank = gs.cmd[2];
    }
}

static void __time_critical_func(finish_block)(void) {
    if (gs.rx_count < GS_BLOCK_SIZE) {
        end_blocks();
        return;
    }

    if (gs.phase == PHASE_READ) {
        gs_stats.blocks_read = gs_stats.blocks_read + 1u;
        gs.address = (uint16_t)(gs.address + GS_BLOCK_SIZE);
        if (gs.next_loaded)
            gs.current ^= 1u;
        gs.loaded = gs.next_loaded;
        gs.next_loaded = false;
    } else {
        gs_stats.blocks_written = gs_stats.blocks_written + 1u;
        store_block();
        gs.store = gs.phase;
        gs.store_pos = gs.phase == PHASE_WRITE ? gs.address : gs.program_pos;
        gs.current ^= 1u;
        if (gs.phase == PHASE_WRITE)
            gs.address = (uint16_t)(gs.address + GS_BLOCK_SIZE);
        else
            gs.program_pos += GS_BLOCK_SIZE;
    }

    gs.remaining -= GS_BLOCK_SIZE;
    if (!gs.remaining)
        end_blocks();
}

void __time_critical_func(gs_protocol_end)(uint32_t now_us) {
    if (gs.rx_count) {
        gs.last_us = now_us;
        if (gs.phase == PHASE_COMMAND)
            run_command();
        else
            finish_block();
    }
    if (gs.phase == PHASE_READ && !gs.loaded) {
        load_block(gs.current, gs.address);
        gs.loaded = true;
    }
    if (gs.phase == PHASE_COMMAND)
        gs.loaded = false;
    gs.device = 0;
    gs.rx_count = gs.tx_count = 0;
}
