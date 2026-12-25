/* Mappers, clock and flash of gb_cart.c */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gb_cart.h"

static uint8_t memory[GB_MEM_RAM + GB_RAM_MAX_SIZE];
static uint32_t now;
static gb_cart_t cart;

void gb_mem_read(uint32_t addr, uint8_t *buf, uint32_t len) {
    assert(len && addr % GB_PAGE_SIZE + len <= GB_PAGE_SIZE && addr + len <= sizeof(memory));
    memcpy(buf, &memory[addr], len);
}
void gb_mem_write(uint32_t addr, const uint8_t *buf, uint32_t len) {
    assert(len && addr % GB_PAGE_SIZE + len <= GB_PAGE_SIZE && addr + len <= sizeof(memory));
    memcpy(&memory[addr], buf, len);
}
uint32_t gb_time_s(void) { return now; }

static uint8_t rd(uint16_t address) {
    uint8_t v;
    gb_cart_read(&cart, address, &v, 1);
    return v;
}
static void wr(uint16_t address, uint8_t value) { gb_cart_write(&cart, address, &value, 1); }

/* The first bytes of each bank are its number */
static void insert(uint8_t type, uint8_t ram, uint32_t rom_size) {
    uint8_t header[GB_HEADER_SIZE] = {0};
    memset(memory, 0xFF, sizeof(memory));
    for (uint32_t bank = 0; bank < rom_size / GB_ROM_BANK_SIZE; bank++) {
        memory[bank * GB_ROM_BANK_SIZE] = (uint8_t)bank;
        memory[bank * GB_ROM_BANK_SIZE + 1] = (uint8_t)(bank >> 8);
    }
    header[0x147] = type;
    header[0x149] = ram;
    gb_cart_insert(&cart, header, rom_size, false);
}
static unsigned bank_at(uint16_t address) { return rd(address) | rd((uint16_t)(address + 1)) << 8; }

static void test_mappers(void) {
    insert(0x00, 0, 0x8000);
    assert(bank_at(0) == 0 && bank_at(0x4000) == 1 && rd(0xA000) == 0xFF && rd(0x8000) == 0xFF && !cart.battery);
    wr(0x2000, 5);
    assert(bank_at(0x4000) == 1);

    insert(0x03, 3, 0x200000);
    assert(cart.mapper == GB_MAPPER_MBC1 && cart.battery && cart.ram_size == 0x8000);
    wr(0x2000, 0);
    assert(bank_at(0x4000) == 1);
    wr(0x2000, 0x12); wr(0x4000, 2);
    assert(bank_at(0x4000) == 0x52 && bank_at(0) == 0);
    wr(0x6000, 1);
    assert(bank_at(0) == 0x40);
    wr(0xA000, 0x55);
    assert(rd(0xA000) == 0xFF && cart.save_changes == 0);
    wr(0x0000, 0x1A); wr(0xA000, 0x55);
    assert(rd(0xA000) == 0x55 && memory[GB_MEM_RAM + 0x4000] == 0x55 && cart.save_changes == 1 && cart.ram_closed == 0);
    wr(0x0000, 0);
    assert(rd(0xA000) == 0xFF && cart.ram_closed == 1);

    insert(0x06, 0, 0x40000);
    assert(cart.mapper == GB_MAPPER_MBC2 && cart.ram_size == 0x200);
    wr(0x2100, 0x1F); wr(0x2000, 0x0A);
    assert(bank_at(0x4000) == 0x0F);
    wr(0xA201, 0x03); /* mirrored, 4 bits */
    assert(rd(0xA001) == 0xF3);

    insert(0x1B, 4, 0x400000);
    assert(cart.mapper == GB_MAPPER_MBC5 && cart.ram_size == 0x20000);
    wr(0x2000, 0); assert(bank_at(0x4000) == 0);
    wr(0x2000, 0xFE); wr(0x3000, 1); assert(bank_at(0x4000) == 0xFE); /* mirrored: 256 banks */
    wr(0x0000, 0x1A); assert(!cart.ram_enabled);
    wr(0x0000, 0x0A); wr(0x4000, 0x0F); wr(0xBFFF, 0x77);
    assert(memory[GB_MEM_RAM + 0x1FFFF] == 0x77);
    insert(0x1E, 3, 0x80000);
    wr(0x0000, 0x0A); wr(0x4000, 0x09); wr(0xA000, 0x11); /* motor and bank 1 */
    assert(memory[GB_MEM_RAM + 0x2000] == 0x11);

    insert(0x99, 0, 0x80000);
    assert(cart.mapper == GB_MAPPER_DATEL);
    wr(0x3F00, 3); wr(0x3FC0, 1);
    assert(bank_at(0x4000) == 0x13);

    /* A file that ends within a bank reads as FFh after that */
    insert(0x19, 0, 0x10000);
    memset(&memory[0x8000], 0x11, 0x8000);
    cart.rom_size = 0x8180;
    uint8_t block[0x200];
    wr(0x2000, 2);
    gb_cart_read(&cart, 0x4080, block, sizeof(block));
    for (unsigned i = 0; i < sizeof(block); i++)
        assert(block[i] == (i < 0x100 ? 0x11 : 0xFF));
}

static void test_clock(void) {
    insert(0x10, 3, 0x100000);
    assert(cart.has_clock);
    uint8_t save[GB_CLOCK_SAVE_SIZE] = {0};
    save[0] = 58; save[4] = 59; save[8] = 23; save[12] = 0xFF; save[16] = 0x01; save[20] = 9;
    gb_cart_set_clock(&cart, save, sizeof(save));
    wr(0x0000, 0x0A); wr(0x4000, 8);
    assert(rd(0xA000) == 9);
    now += 2;
    wr(0x6000, 0); wr(0x6000, 1);
    assert(rd(0xA000) == 0);
    wr(0x4000, 0x0B); assert(rd(0xA000) == 0);
    wr(0x4000, 0x0C); assert(rd(0xA000) == 0x80); /* day 512: carry */

    /* The footer has the time that passed since, and the time of day */
    now += 65;
    uint8_t out[GB_CLOCK_SAVE_SIZE];
    gb_cart_get_clock(&cart, 0x1122334455667788u, out);
    assert(out[0] == 5 && out[4] == 1 && out[16] == 0x80 && out[20] == 0 && out[40] == 0x88 && out[47] == 0x11);

    wr(0xA000, 0x40); /* halt */
    assert(cart.save_changes == 1);
    now += 1000;
    wr(0x6000, 0); wr(0x6000, 1);
    wr(0x4000, 8);
    assert(rd(0xA000) == 5);
}

static void test_flash(void) {
    uint8_t header[GB_HEADER_SIZE] = {0}, data[0x180], block[0x100];
    memset(memory, 0x00, sizeof(memory));
    gb_cart_insert(&cart, header, GB_FLASH_SIZE, true);
    for (unsigned i = 0; i < sizeof(data); i++)
        data[i] = (uint8_t)(i | 0x80);
    gb_cart_program_flash(&cart, 0, data, sizeof(data));
    assert(rd(0) == 0 && cart.flash_changes == 1); /* bits are not set */
    gb_cart_erase_flash(&cart);
    gb_cart_read(&cart, 0x0100, block, sizeof(block));
    for (unsigned i = 0; i < sizeof(block); i++)
        assert(block[i] == 0xFF);

    wr(0x3FC0, 1);
    const uint32_t pos = gb_cart_flash_pos(&cart, 3, 0x4040);
    assert(pos == 0x40000 + 3 * 0x4000 + 0x40);
    gb_cart_program_flash(&cart, pos, data, sizeof(data));
    wr(0x3F00, 3);
    assert(rd(0x403F) == 0xFF && rd(0x4040) == 0x80 && rd(0x4041) == 0x81 && rd(0x41BF) == data[0x17F] && rd(0x41C0) == 0xFF);
    data[0] = 0x0F;
    gb_cart_program_flash(&cart, pos, data, 1);
    assert(rd(0x4040) == 0x00);
    gb_cart_program_flash(&cart, GB_FLASH_SIZE - 1, data, 2); /* wraps */
    assert(memory[GB_FLASH_SIZE - 1] == 0x0F && rd(0) == 0x81);
}

int main(void) {
    test_mappers();
    test_clock();
    test_flash();
    puts("Game Studio cartridge: OK");
    return 0;
}
