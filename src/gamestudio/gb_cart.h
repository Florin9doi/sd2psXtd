#pragma once

/*
 * A GB cartridge as seen from its edge connector: ROM, battery RAM, clock and
 * the memory bank controller. Plain C without hardware access, see
 * tests/gamestudio.
 *
 * ROM and RAM are in external memory behind gb_mem_read()/gb_mem_write().
 * Core 1 owns the cartridge while it is inserted. Core 0 may then only read
 * the memory and the volatile counters, and call gb_cart_get_clock().
 */

#include <stdbool.h>
#include <stdint.h>

#define GB_HEADER_SIZE    0x150u
#define GB_ROM_BANK_SIZE  0x4000u
#define GB_RAM_BANK_SIZE  0x2000u
#define GB_PAGE_SIZE      0x100u
/* The disc cannot read larger ROMs correctly. */
#define GB_ROM_MAX_SIZE   (4u * 1024u * 1024u)
#define GB_RAM_MAX_SIZE   0x20000u
/* SST39SF040, the flash chip whose ID the disc accepts */
#define GB_FLASH_SIZE     0x80000u
#define GB_FLASH_ID       0xBFB7u
#define GB_CLOCK_SAVE_SIZE 48u

/* Addresses in the external memory */
#define GB_MEM_ROM 0u
#define GB_MEM_RAM GB_ROM_MAX_SIZE

typedef enum {
    GB_MAPPER_NONE, /* ROM only, or ROM + RAM without banking */
    GB_MAPPER_MBC1,
    GB_MAPPER_MBC2,
    GB_MAPPER_MBC3,
    GB_MAPPER_MBC5,
    GB_MAPPER_DATEL, /* "Games-to-Go" flash cartridge */
} gb_mapper_t;

typedef struct {
    uint8_t regs[5];    /* seconds, minutes, hours, day, day bit 8/halt/carry */
    uint8_t latched[5];
    uint32_t time;      /* gb_time_s() that regs belong to */
} gb_clock_t;

typedef struct {
    uint32_t rom_size;
    uint32_t ram_size;
    uint32_t rom_bank_mask;
    uint8_t type; /* header byte 0x147 */
    gb_mapper_t mapper;
    bool battery;
    bool has_clock;
    bool flash;

    /* Memory bank controller */
    bool ram_enabled;
    bool mode;          /* MBC1 banking mode */
    uint16_t rom_bank;
    uint8_t ram_bank;   /* MBC1: also upper ROM bank bits, Datel: flash half */
    uint8_t latch;

    gb_clock_t clock;
    volatile uint32_t clock_seq; /* odd while clock changes */

    /* Pages of the flash that read as FFh since the last erase. Erasing the
     * memory itself would take longer than the disc may wait. */
    uint32_t erased[GB_FLASH_SIZE / GB_PAGE_SIZE / 32u];

    volatile uint32_t save_changes;  /* battery RAM or clock written */
    volatile uint32_t flash_changes; /* flash erased or programmed */
    volatile uint32_t ram_closed;    /* RAM disabled: the save is complete */
} gb_cart_t;

/* Provided by the user of this module */
void gb_mem_read(uint32_t addr, uint8_t *buf, uint32_t len);
void gb_mem_write(uint32_t addr, const uint8_t *buf, uint32_t len);
uint32_t gb_time_s(void); /* monotonic */

/* The ROM must already be in memory, the RAM is filled in by the caller
 * afterwards. header is the first GB_HEADER_SIZE bytes of the ROM. */
void gb_cart_insert(gb_cart_t *cart, const uint8_t *header, uint32_t rom_size, bool flash);

void gb_cart_read(gb_cart_t *cart, uint16_t address, uint8_t *buf, uint32_t len);
void gb_cart_write(gb_cart_t *cart, uint16_t address, const uint8_t *buf, uint32_t len);

void gb_cart_erase_flash(gb_cart_t *cart);
void gb_cart_program_flash(gb_cart_t *cart, uint32_t pos, const uint8_t *data, uint32_t len);
/* Start of a bank in the flash, for gb_cart_program_flash() */
uint32_t gb_cart_flash_pos(const gb_cart_t *cart, uint8_t bank, uint16_t offset);

/* ROM or flash by its position in the file. Any core. */
void gb_cart_read_rom(const gb_cart_t *cart, uint32_t pos, uint8_t *buf, uint32_t len);

/* Clock footer of a .sav file, in the format of most emulators: 5 registers
 * and 5 latched registers as 32 bit values, then the time of day (64 bit, or
 * 32 bit in old files). Without a time of day here the one in the file only
 * advances while the device has power. */
void gb_cart_set_clock(gb_cart_t *cart, const uint8_t *data, uint32_t len);
void gb_cart_get_clock(const gb_cart_t *cart, uint64_t file_time, uint8_t data[GB_CLOCK_SAVE_SIZE]);

const char *gb_mapper_name(gb_mapper_t mapper);
