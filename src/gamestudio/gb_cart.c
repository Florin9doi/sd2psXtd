#include "gb_cart.h"

#include <stdatomic.h>
#include <string.h>

#include "pico.h"

#define CLOCK_DAY_HIGH 0x01u
#define CLOCK_HALT     0x40u
#define CLOCK_CARRY    0x80u

#define HEADER_TYPE     0x147u
#define HEADER_RAM_SIZE 0x149u

static gb_mapper_t get_mapper(uint8_t type) {
    if (type >= 0x01 && type <= 0x03)
        return GB_MAPPER_MBC1;
    if (type == 0x05 || type == 0x06)
        return GB_MAPPER_MBC2;
    if (type >= 0x0F && type <= 0x13)
        return GB_MAPPER_MBC3;
    if (type >= 0x19 && type <= 0x1E)
        return GB_MAPPER_MBC5;
    /* Not official values. The games on the Game Studio disc have them. */
    if (type >= 0x97 && type <= 0x99)
        return GB_MAPPER_DATEL;
    return GB_MAPPER_NONE;
}

const char *gb_mapper_name(gb_mapper_t mapper) {
    static const char *const names[] = {"ROM", "MBC1", "MBC2", "MBC3", "MBC5", "Datel"};
    return names[mapper];
}

void gb_cart_insert(gb_cart_t *cart, const uint8_t *header, uint32_t rom_size, bool flash) {
    static const uint32_t ram_sizes[] = {0, 0x800, 0x2000, 0x8000, 0x20000, 0x10000};

    memset(cart, 0, sizeof(*cart));
    cart->rom_size = rom_size;
    cart->flash = flash;
    cart->rom_bank = 1;
    cart->latch = 0xFF;
    cart->clock.time = gb_time_s();
    cart->type = rom_size > HEADER_TYPE ? header[HEADER_TYPE] : 0;
    /* The mapper of the flash cartridge does not depend on its contents. */
    cart->mapper = flash ? GB_MAPPER_DATEL : get_mapper(cart->type);

    const uint32_t banks = (rom_size + GB_ROM_BANK_SIZE - 1u) / GB_ROM_BANK_SIZE;
    uint32_t mapped = 2;
    while (mapped < banks)
        mapped *= 2u;
    cart->rom_bank_mask = mapped - 1u;

    if (cart->mapper == GB_MAPPER_DATEL)
        return;

    if (cart->mapper == GB_MAPPER_MBC2)
        cart->ram_size = 0x200;
    else if (rom_size > HEADER_RAM_SIZE && header[HEADER_RAM_SIZE] < sizeof(ram_sizes) / sizeof(ram_sizes[0]))
        cart->ram_size = ram_sizes[header[HEADER_RAM_SIZE]];

    switch (cart->type) {
        case 0x03: case 0x06: case 0x09: case 0x0F: case 0x10: case 0x13: case 0x1B: case 0x1E:
            cart->battery = true;
            break;
        default:
            break;
    }
    cart->has_clock = cart->type == 0x0F || cart->type == 0x10;
    /* Without a mapper there is nothing that could disable the RAM. */
    cart->ram_enabled = cart->mapper == GB_MAPPER_NONE;
}

/* ------------------------------------------------------------------- clock */

static void __time_critical_func(clock_advance)(gb_clock_t *clock, uint32_t now) {
    uint8_t *regs = clock->regs;
    const uint32_t elapsed = now - clock->time;
    clock->time = now;
    if (elapsed == 0 || (regs[4] & CLOCK_HALT))
        return;

    uint32_t t = regs[0] + elapsed;
    regs[0] = (uint8_t)(t % 60u);
    t = regs[1] + t / 60u;
    regs[1] = (uint8_t)(t % 60u);
    t = regs[2] + t / 60u;
    regs[2] = (uint8_t)(t % 24u);
    t = (regs[3] | ((regs[4] & CLOCK_DAY_HIGH) << 8)) + t / 24u;
    regs[3] = (uint8_t)t;
    regs[4] = (uint8_t)((regs[4] & CLOCK_CARRY) | ((t >> 8) & CLOCK_DAY_HIGH) | (t > 0x1FFu ? CLOCK_CARRY : 0u));
}

static inline void clock_begin(gb_cart_t *cart) {
    cart->clock_seq = cart->clock_seq + 1u;
    atomic_thread_fence(memory_order_seq_cst);
}

static inline void clock_end(gb_cart_t *cart) {
    atomic_thread_fence(memory_order_seq_cst);
    cart->clock_seq = cart->clock_seq + 1u;
}

static inline bool clock_selected(const gb_cart_t *cart) {
    return cart->has_clock && cart->ram_enabled && cart->ram_bank >= 0x08 && cart->ram_bank <= 0x0C;
}

void gb_cart_set_clock(gb_cart_t *cart, const uint8_t *data, uint32_t len) {
    if (!cart->has_clock || len < GB_CLOCK_SAVE_SIZE - 4u)
        return;
    for (uint32_t i = 0; i < 5; i++) {
        cart->clock.regs[i] = data[i * 4u];
        cart->clock.latched[i] = data[20u + i * 4u];
    }
    cart->clock.time = gb_time_s();
}

void gb_cart_get_clock(const gb_cart_t *cart, uint64_t file_time, uint8_t data[GB_CLOCK_SAVE_SIZE]) {
    gb_clock_t clock;
    uint32_t seq;
    do {
        seq = cart->clock_seq;
        atomic_thread_fence(memory_order_seq_cst);
        clock = cart->clock;
        atomic_thread_fence(memory_order_seq_cst);
    } while ((seq & 1u) || seq != cart->clock_seq);

    clock_advance(&clock, gb_time_s());
    memset(data, 0, GB_CLOCK_SAVE_SIZE);
    for (uint32_t i = 0; i < 5; i++) {
        data[i * 4u] = clock.regs[i];
        data[20u + i * 4u] = clock.latched[i];
    }
    for (uint32_t i = 0; i < 8; i++)
        data[40u + i] = (uint8_t)(file_time >> (i * 8u));
}

/* --------------------------------------------------------------------- bus */

static inline bool page_erased(const gb_cart_t *cart, uint32_t pos) {
    const uint32_t page = pos / GB_PAGE_SIZE;
    return cart->flash && page < GB_FLASH_SIZE / GB_PAGE_SIZE && (cart->erased[page / 32u] >> (page % 32u)) & 1u;
}

void __time_critical_func(gb_cart_read_rom)(const gb_cart_t *cart, uint32_t pos, uint8_t *buf, uint32_t len) {
    while (len) {
        uint32_t run = GB_PAGE_SIZE - pos % GB_PAGE_SIZE;
        if (run > len)
            run = len;
        uint32_t valid = pos < cart->rom_size ? cart->rom_size - pos : 0;
        if (valid > run)
            valid = run;
        if (page_erased(cart, pos))
            valid = 0;
        if (valid)
            gb_mem_read(GB_MEM_ROM + pos, buf, valid);
        if (valid < run)
            memset(buf + valid, 0xFF, run - valid);
        pos += run;
        buf += run;
        len -= run;
    }
}

static bool __time_critical_func(get_ram_offset)(const gb_cart_t *cart, uint16_t address, uint32_t *offset) {
    if (!cart->ram_enabled || !cart->ram_size)
        return false;

    uint32_t bank = 0;
    if (cart->mapper == GB_MAPPER_MBC1) {
        bank = cart->mode ? cart->ram_bank : 0;
    } else if (cart->mapper == GB_MAPPER_MBC3) {
        if (cart->ram_bank >= 0x08)
            return false;
        bank = cart->ram_bank;
    } else if (cart->mapper == GB_MAPPER_MBC5) {
        /* Bit 3 is the motor on cartridges with rumble. */
        bank = cart->ram_bank & (cart->type >= 0x1C ? 0x07u : 0x0Fu);
    }

    /* Smaller chips are mirrored. All sizes are powers of two. */
    *offset = (bank * GB_RAM_BANK_SIZE + (address & (GB_RAM_BANK_SIZE - 1u))) & (cart->ram_size - 1u);
    return true;
}

/* Reads within one page. All regions, banks and mirrors are page aligned. */
static void __time_critical_func(read_page)(gb_cart_t *cart, uint16_t address, uint8_t *buf, uint32_t len) {
    if (address < 0x8000) {
        uint32_t bank = 0;
        if (address < 0x4000) {
            if (cart->mapper == GB_MAPPER_MBC1 && cart->mode)
                bank = (uint32_t)cart->ram_bank << 5;
        } else {
            bank = cart->rom_bank;
            if (cart->mapper == GB_MAPPER_MBC1)
                bank |= (uint32_t)cart->ram_bank << 5;
            else if (cart->mapper == GB_MAPPER_DATEL)
                bank |= (uint32_t)cart->ram_bank << 4;
        }
        gb_cart_read_rom(cart, (bank & cart->rom_bank_mask) * GB_ROM_BANK_SIZE + (address & (GB_ROM_BANK_SIZE - 1u)),
                         buf, len);
        return;
    }

    if (address >= 0xA000 && address < 0xC000) {
        uint32_t offset;
        if (get_ram_offset(cart, address, &offset)) {
            gb_mem_read(GB_MEM_RAM + offset, buf, len);
            if (cart->mapper == GB_MAPPER_MBC2) /* 4 bits wide */
                for (uint32_t i = 0; i < len; i++)
                    buf[i] |= 0xF0;
            return;
        }
        if (clock_selected(cart)) {
            memset(buf, cart->clock.latched[cart->ram_bank - 0x08], len);
            return;
        }
    }

    memset(buf, 0xFF, len);
}

void __time_critical_func(gb_cart_read)(gb_cart_t *cart, uint16_t address, uint8_t *buf, uint32_t len) {
    while (len) {
        uint32_t run = GB_PAGE_SIZE - address % GB_PAGE_SIZE;
        if (run > len)
            run = len;
        read_page(cart, address, buf, run);
        address = (uint16_t)(address + run);
        buf += run;
        len -= run;
    }
}

static inline uint8_t at_least_1(uint8_t value) {
    return value ? value : 1;
}

static void __time_critical_func(write_register)(gb_cart_t *cart, uint16_t address, uint8_t value) {
    const bool enable = (value & 0x0F) == 0x0A;

    /* No switch statements here: their tables would be in flash. */
    if (cart->mapper == GB_MAPPER_MBC1) {
        if (address < 0x2000)
            cart->ram_enabled = enable;
        else if (address < 0x4000)
            cart->rom_bank = at_least_1(value & 0x1F);
        else if (address < 0x6000)
            cart->ram_bank = value & 0x03;
        else
            cart->mode = value & 0x01;
    } else if (cart->mapper == GB_MAPPER_MBC2) {
        /* One register each, selected by bit 8 of the address */
        if (address >= 0x4000)
            return;
        if (address & 0x100)
            cart->rom_bank = at_least_1(value & 0x0F);
        else
            cart->ram_enabled = enable;
    } else if (cart->mapper == GB_MAPPER_MBC3) {
        if (address < 0x2000) {
            cart->ram_enabled = enable;
        } else if (address < 0x4000) {
            /* 8 bits instead of 7 for the MBC30, no difference for smaller ROMs */
            cart->rom_bank = at_least_1(value);
        } else if (address < 0x6000) {
            cart->ram_bank = value & 0x0F;
        } else {
            if (cart->latch == 0 && value == 1) {
                clock_begin(cart);
                clock_advance(&cart->clock, gb_time_s());
                for (uint32_t i = 0; i < 5; i++)
                    cart->clock.latched[i] = cart->clock.regs[i];
                clock_end(cart);
            }
            cart->latch = value;
        }
    } else if (cart->mapper == GB_MAPPER_MBC5) {
        if (address < 0x2000)
            cart->ram_enabled = value == 0x0A;
        else if (address < 0x3000)
            cart->rom_bank = (uint16_t)((cart->rom_bank & 0x100u) | value);
        else if (address < 0x4000)
            cart->rom_bank = (uint16_t)((cart->rom_bank & 0xFFu) | ((value & 0x01u) << 8));
        else if (address < 0x6000)
            cart->ram_bank = value & 0x0F;
    } else if (cart->mapper == GB_MAPPER_DATEL) {
        /* Taken from what the disc writes, the real address decoding is not
         * known. Type 98h selects all 32 banks with the first register, type
         * 99h selects the upper 16 with the second. */
        if (address >= 0x3FC0 && address < 0x4000)
            cart->ram_bank = value & 0x01;
        else if (address >= 0x3F00 && address < 0x3FC0)
            cart->rom_bank = value & 0x1F;
    }
}

static void __time_critical_func(write_page)(gb_cart_t *cart, uint16_t address, const uint8_t *buf, uint32_t len) {
    if (address >= 0xA000 && address < 0xC000) {
        uint32_t offset;
        if (get_ram_offset(cart, address, &offset)) {
            gb_mem_write(GB_MEM_RAM + offset, buf, len);
            if (cart->battery)
                cart->save_changes = cart->save_changes + 1u;
        } else if (clock_selected(cart)) {
            clock_begin(cart);
            clock_advance(&cart->clock, gb_time_s());
            cart->clock.regs[cart->ram_bank - 0x08] = buf[len - 1u];
            clock_end(cart);
            cart->save_changes = cart->save_changes + 1u;
        }
        return;
    }
    if (address >= 0x8000)
        return;

    for (uint32_t i = 0; i < len; i++) {
        const bool was_enabled = cart->ram_enabled;
        write_register(cart, (uint16_t)(address + i), buf[i]);
        if (was_enabled && !cart->ram_enabled)
            cart->ram_closed = cart->ram_closed + 1u;
    }
}

void __time_critical_func(gb_cart_write)(gb_cart_t *cart, uint16_t address, const uint8_t *buf, uint32_t len) {
    while (len) {
        uint32_t run = GB_PAGE_SIZE - address % GB_PAGE_SIZE;
        if (run > len)
            run = len;
        write_page(cart, address, buf, run);
        address = (uint16_t)(address + run);
        buf += run;
        len -= run;
    }
}

/* ------------------------------------------------------------------- flash */

void __time_critical_func(gb_cart_erase_flash)(gb_cart_t *cart) {
    if (!cart->flash)
        return;
    memset(cart->erased, 0xFF, sizeof(cart->erased));
    cart->flash_changes = cart->flash_changes + 1u;
}

uint32_t __time_critical_func(gb_cart_flash_pos)(const gb_cart_t *cart, uint8_t bank, uint16_t offset) {
    return (bank * GB_ROM_BANK_SIZE + cart->ram_bank * (GB_FLASH_SIZE / 2u) + (offset & (GB_ROM_BANK_SIZE - 1u))) %
           GB_FLASH_SIZE;
}

void __time_critical_func(gb_cart_program_flash)(gb_cart_t *cart, uint32_t pos, const uint8_t *data, uint32_t len) {
    static uint8_t page[GB_PAGE_SIZE]; /* Core 1 only */

    if (!cart->flash)
        return;
    while (len) {
        pos %= GB_FLASH_SIZE;
        const uint32_t start = pos % GB_PAGE_SIZE;
        uint32_t run = GB_PAGE_SIZE - start;
        if (run > len)
            run = len;
        /* Programming can only clear bits, setting them needs an erase. */
        gb_cart_read_rom(cart, pos - start, page, GB_PAGE_SIZE);
        for (uint32_t i = 0; i < run; i++)
            page[start + i] &= data[i];
        gb_mem_write(GB_MEM_ROM + pos - start, page, GB_PAGE_SIZE);
        const uint32_t index = pos / GB_PAGE_SIZE;
        cart->erased[index / 32u] &= ~(1u << (index % 32u));
        pos += run;
        data += run;
        len -= run;
    }
    cart->flash_changes = cart->flash_changes + 1u;
}
