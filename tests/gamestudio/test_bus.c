/*
 * The Core 1 code and the PIO programs of Game Studio mode against a SIO2
 * host, cycle by cycle at 240 MHz. gs_bus.c is included to run its loop.
 * The host does what the driver on the disc does: it waits for ACK between
 * bytes, and sends the first byte of a transaction without waiting.
 */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim.h"
#include "pio_programs.inc" /* from gamestudio_spi.pio, see run.py */
#include "gs_bus.c"

#define CYCLES_PER_US 240u

/* -------------------------------------------------------------------- PIO */

typedef struct {
    bool enabled;
    pio_sm_config c;
    uint pc, x;
    uint32_t osr, isr;
    uint osr_count, isr_count;
    uint32_t fifo[8];
    uint head, count;
} machine_t;

static machine_t machines[4];
static uint64_t cycles;
static bool sel = true, clk = true, cmd = true;
static uint32_t pin_values, pin_dirs;
static bool sel_latch;
static iobank0_hw_t iobank;
static timer_hw_t timer;

static uint32_t fifo_pop(machine_t *m) {
    assert(m->count);
    const uint32_t value = m->fifo[m->head];
    m->head = (m->head + 1) % 8;
    m->count--;
    return value;
}

static void fifo_push(machine_t *m, uint32_t value) {
    assert(m->count < 8);
    m->fifo[(m->head + m->count++) % 8] = value;
}

static void set_pin(uint32_t *reg, uint pin, bool value) {
    *reg = (*reg & ~(1u << pin)) | ((uint32_t)value << pin);
}

static bool level(uint pin) {
    return pin == PIN_PSX_SEL ? sel : pin == PIN_PSX_CLK ? clk : cmd;
}

/* What the console sees; the lines have pull-ups */
static bool driven(uint pin) {
    return (pin_dirs >> pin) & 1u &&
           ((iobank.io[pin].ctrl >> IO_BANK0_GPIO0_CTRL_OEOVER_LSB) & 3u) == GPIO_OVERRIDE_NORMAL;
}

static bool line(uint pin) {
    return driven(pin) ? (pin_values >> pin) & 1u : true;
}

static void machine_step(machine_t *m) {
    const instruction_t *code = programs[m->c.program].code;
    const instruction_t *i = &code[m->pc];
    uint next = m->pc == programs[m->c.program].wrap ? programs[m->c.program].wrap_target : m->pc + 1;

    if (m->c.autopull && i->op != OP_OUT && i->op != OP_PULL && m->osr_count >= m->c.pull_bits && m->count) {
        m->osr = fifo_pop(m);
        m->osr_count = 0;
    }

    switch (i->op) {
        case OP_WAIT:
            if (level(i->b) != (bool)i->a)
                return;
            break;
        case OP_IN: {
            if (m->isr_count + 1 == m->c.push_bits && m->count == 8)
                return; /* stalls, bits are lost */
            const uint32_t bit = level(m->c.in_pin);
            m->isr = m->c.in_right ? (m->isr >> 1) | (bit << 31) : (m->isr << 1) | bit;
            if (++m->isr_count == m->c.push_bits) {
                fifo_push(m, m->isr);
                m->isr = m->isr_count = 0;
            }
            break;
        }
        case OP_PULL:
            if (m->osr_count >= m->c.pull_bits) {
                if (!m->count)
                    return;
                m->osr = fifo_pop(m);
                m->osr_count = 0;
            }
            break;
        case OP_OUT:
            if (m->osr_count >= m->c.pull_bits) {
                if (m->count) {
                    m->osr = fifo_pop(m);
                    m->osr_count = 0;
                }
                return;
            }
            set_pin(&pin_values, m->c.out_pin, m->c.out_right ? m->osr & 1u : m->osr >> 31);
            m->osr = m->c.out_right ? m->osr >> 1 : m->osr << 1;
            m->osr_count++;
            break;
        case OP_SET_PINS: set_pin(&pin_values, m->c.set_pin, i->a); break;
        case OP_SET_PINDIRS: set_pin(&pin_dirs, m->c.set_pin, i->a); break;
        case OP_SET_X: m->x = i->a; break;
        case OP_JMP_X_DEC:
            if (m->x-- != 0)
                next = i->a;
            break;
        case OP_JMP_NOT_OSRE:
            if (m->osr_count < m->c.pull_bits)
                next = i->a;
            break;
    }
    m->pc = next;
}

/* ------------------------------------------------------------------- host */

typedef struct {
    const uint8_t *tx;
    uint8_t *rx;
    uint len;
    uint half;      /* cycles per half clock */
    uint gap;       /* cycles before the transaction */
    bool ack_lost;  /* result: the device did not answer */
    bool dat_driven, first_dat_driven;
} transaction_t;

static transaction_t *queue;
static uint queue_len, queue_pos;
static enum { HOST_GAP, HOST_SETUP, HOST_LOW, HOST_HIGH, HOST_ACK, HOST_HOLD, HOST_DONE } host_state = HOST_DONE;
static uint64_t host_time;
static uint host_byte, host_bit;
static jmp_buf core1_exit;
static bool in_core1;

static void host_enter(int state, uint delay) {
    host_state = state;
    host_time = cycles + delay;
}

static void host_step(void) {
    transaction_t *t = &queue[queue_pos];
    if (host_state == HOST_DONE)
        return;
    if (sel)
        assert(!driven(PIN_PSX_DAT) || cycles < host_time); /* released soon after the deselect */
    if (host_state == HOST_ACK && !line(PIN_PSX_ACK)) {
        host_bit = 0;
        clk = false;
        cmd = t->tx[host_byte] >> 0 & 1;
        host_enter(HOST_LOW, t->half);
        return;
    }
    if (cycles < host_time)
        return;
    switch (host_state) {
        case HOST_GAP:
            sel = false;
            host_byte = host_bit = 0;
            host_enter(HOST_SETUP, 5 * CYCLES_PER_US / 2);
            break;
        case HOST_SETUP:
            clk = false;
            cmd = t->tx[0] & 1;
            host_enter(HOST_LOW, t->half);
            break;
        case HOST_LOW:
            clk = true;
            t->rx[host_byte] = (uint8_t)((t->rx[host_byte] >> 1) | (line(PIN_PSX_DAT) << 7)); /* LSB first */
            if (driven(PIN_PSX_DAT)) {
                t->dat_driven = true;
                t->first_dat_driven |= host_byte == 0;
            }
            host_enter(HOST_HIGH, t->half);
            break;
        case HOST_HIGH:
            if (++host_bit < 8) {
                clk = false;
                cmd = (t->tx[host_byte] >> host_bit) & 1;
                host_enter(HOST_LOW, t->half);
            } else if (++host_byte < t->len) {
                host_enter(HOST_ACK, 1400 * CYCLES_PER_US); /* 0xffff at 48 MHz */
            } else {
                host_enter(HOST_HOLD, CYCLES_PER_US);
            }
            break;
        case HOST_ACK:
            t->ack_lost = true;
            host_enter(HOST_HOLD, 0);
            break;
        case HOST_HOLD:
            sel = true;
            sel_latch = true;
            if (++queue_pos < queue_len)
                host_enter(HOST_GAP, queue[queue_pos].gap);
            else
                host_enter(HOST_DONE, 0);
            break;
        default:
            break;
    }
}

/* ---------------------------------------------------------------- SDK side */

static void advance(uint n) {
    /* An acknowledge is a write without the marker of the last read */
    if (!(iobank.intr[PIN_PSX_SEL / 8] & 1u) && iobank.intr[PIN_PSX_SEL / 8] & SEL_RISE_BIT_)
        sel_latch = false;
    while (n--) {
        cycles++;
        host_step();
        for (uint i = 0; i < 4; i++)
            if (machines[i].enabled)
                machine_step(&machines[i]);
    }
    iobank.intr[PIN_PSX_SEL / 8] = 1u | (sel_latch ? SEL_RISE_BIT_ : 0);
    timer.timerawl = (uint32_t)(cycles / CYCLES_PER_US);
    if (in_core1 && host_state == HOST_DONE && cycles > host_time + 100 * CYCLES_PER_US)
        longjmp(core1_exit, 1);
}

iobank0_hw_t *sim_iobank0(void) { advance(10); return &iobank; }
timer_hw_t *sim_timer(void) { advance(6); return &timer; }
uint32_t time_us_32(void) { return timer.timerawl; }
void gpio_init(uint pin) { iobank.io[pin].ctrl = 0; }
void multicore_launch_core1(void (*entry)(void)) { (void)entry; }
void multicore_reset_core1(void) {}

static const char *const names[] = {"gs_reader", "gs_writer", "gs_gate"};
int pio_add_program(PIO pio, const pio_program_t *program) {
    (void)pio;
    for (int i = 0; i < 3; i++)
        if (!strcmp(names[i], program->name))
            return i * 0x100; /* offsets only have to be distinct */
    abort();
}
void pio_remove_program(PIO pio, const pio_program_t *program, uint offset) { (void)pio; (void)program; (void)offset; }
int pio_claim_unused_sm(PIO pio, bool required) { (void)pio; (void)required; static int next; return next++ % 4; }
void pio_sm_unclaim(PIO pio, uint n) { (void)pio; (void)n; }
void pio_gpio_init(PIO pio, uint pin) { (void)pio; gpio_init(pin); }
void pio_sm_set_pins_with_mask(PIO pio, uint n, uint32_t v, uint32_t mask) { (void)pio; (void)n; pin_values = (pin_values & ~mask) | v; }
void pio_sm_set_pindirs_with_mask(PIO pio, uint n, uint32_t v, uint32_t mask) { (void)pio; (void)n; pin_dirs = (pin_dirs & ~mask) | v; }
void pio_set_sm_mask_enabled(PIO pio, uint32_t mask, bool enabled) {
    (void)pio;
    advance(4);
    for (uint i = 0; i < 4; i++)
        if (mask >> i & 1)
            machines[i].enabled = enabled;
}
void pio_enable_sm_mask_in_sync(PIO pio, uint32_t mask) { pio_set_sm_mask_enabled(pio, mask, true); }
void pio_restart_sm_mask(PIO pio, uint32_t mask) {
    (void)pio;
    advance(4);
    for (uint i = 0; i < 4; i++)
        if (mask >> i & 1) {
            machines[i].isr = machines[i].isr_count = 0;
            machines[i].osr_count = 32;
        }
}
void pio_sm_clear_fifos(PIO pio, uint n) { (void)pio; advance(6); machines[n].head = machines[n].count = 0; }
pio_sm_config sim_default_config(const pio_program_t *program, uint offset) {
    pio_sm_config c = {.program = (int)(offset / 0x100), .push_bits = 32, .pull_bits = 32};
    assert(!strcmp(names[c.program], program->name));
    return c;
}
void pio_sm_init(PIO pio, uint n, uint offset, const pio_sm_config *c) {
    (void)pio;
    (void)offset;
    machines[n] = (machine_t){.c = *c, .osr_count = 32};
}
bool pio_sm_is_rx_fifo_empty(PIO pio, uint n) { (void)pio; advance(8); return !machines[n].count; }
bool pio_sm_is_tx_fifo_full(PIO pio, uint n) { (void)pio; advance(8); return machines[n].count == 8; }
uint32_t pio_sm_get(PIO pio, uint n) { (void)pio; advance(6); return fifo_pop(&machines[n]); }
void pio_sm_put(PIO pio, uint n, uint32_t value) { (void)pio; advance(6); fifo_push(&machines[n], value); }
void pio_sm_exec(PIO pio, uint n, uint instruction) {
    (void)pio;
    advance(4);
    if (instruction & 0x8000u)
        set_pin(&pin_values, machines[n].c.set_pin, instruction & 1);
    else
        machines[n].pc = instruction % 0x100;
}

/* -------------------------------------------------------------- cartridge */

static uint8_t memory[GB_MEM_RAM + GB_RAM_MAX_SIZE];
static uint mem_delay; /* PSRAM transfer, plus waiting for one of Core 0 */
void gb_mem_read(uint32_t addr, uint8_t *buf, uint32_t len) {
    advance(mem_delay);
    memcpy(buf, &memory[addr], len);
}
void gb_mem_write(uint32_t addr, const uint8_t *buf, uint32_t len) {
    advance(mem_delay);
    memcpy(&memory[addr], buf, len);
}
uint32_t gb_time_s(void) { return (uint32_t)(cycles / CYCLES_PER_US / 1000000u); }

/* ------------------------------------------------------------------ tests */

static uint8_t rev(uint8_t v) {
    uint8_t r = 0;
    for (int i = 0; i < 8; i++)
        r = (uint8_t)(r << 1 | (v >> i & 1));
    return r;
}

static transaction_t script[600];
static uint script_len;
static uint8_t tx_data[600][256], rx_data[600][256];
static uint half_clock, gap;

/* Bytes before the bit reversal, as in gs_protocol.c */
static uint add(const uint8_t *data, uint len) {
    const uint n = script_len++;
    assert(n < 600);
    for (uint i = 0; i < len; i++)
        tx_data[n][i] = data ? rev(data[i]) : 0xFF;
    script[n] = (transaction_t){.tx = tx_data[n], .rx = rx_data[n], .len = len, .half = half_clock, .gap = gap};
    return n;
}
#define ADD(...) add((const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

static uint8_t reply(uint n, uint i) { return rev(rx_data[n][i]); }

static void run(void) {
    queue = script;
    queue_len = script_len;
    queue_pos = 0;
    host_enter(HOST_GAP, 100 * CYCLES_PER_US);
    /* The last transaction has to be processed as well */
    in_core1 = true;
    if (!setjmp(core1_exit))
        core1_main();
    in_core1 = false;
    core1_stopped = true;
    script_len = 0;
}

static bool block_ok(uint n, const uint8_t *expected) {
    if (script[n].ack_lost)
        return false;
    for (uint i = 0; i < 0x100; i++)
        if (reply(n, i) != expected[i])
            return false;
    return true;
}

/* A bank, a RAM write and read back, the flash. False if a byte is wrong. */
static bool transfers(gb_cart_t *cart, bool flash) {
    static uint8_t pattern[0x4000];
    for (uint i = 0; i < sizeof(pattern); i++)
        pattern[i] = (uint8_t)(i * 13 + (i >> 8) * 7 + 1);
    bool ok = true;

    gs_bus_start();
    requested_cart = cart; /* as gs_bus_set_cart(), which waits for Core 1 */
    request_count++;

    if (!flash) {
        ADD(0x41, 0x02, 0x00, 0x20, 0x03);
        ADD(0x41, 0x00, 0x00, 0x40);
        ADD(0x41, 0x07);
        const uint rom = script_len;
        for (uint i = 0; i < 0x40; i++)
            add(NULL, 0x100);
        const uint version = ADD(0x41, 0x0F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
        const uint byte = ADD(0x41, 0x01, 0x23, 0x41, 0xFF);
        ADD(0x41, 0x02, 0x00, 0x00, 0x0A);
        ADD(0x41, 0x00, 0x00, 0xA0);
        for (uint i = 0; i < 4; i++) {
            ADD(0x41, 0x0A);
            add(&pattern[i * 0x100], 0x100);
        }
        ADD(0x41, 0x00, 0x00, 0xA0);
        ADD(0x41, 0x06);
        const uint ram = script_len;
        for (uint i = 0; i < 0x20; i++)
            add(NULL, 0x100);
        run();
        for (uint i = 0; i < 0x40; i++)
            ok &= block_ok(rom + i, &memory[3 * 0x4000 + i * 0x100]);
        ok &= reply(version, 2) == 'G' && reply(version, 3) == 'B' && reply(version, 4) == 'R' && reply(version, 5) == 0;
        ok &= reply(byte, 4) == memory[3 * 0x4000 + 0x123];
        for (uint i = 0; i < 4; i++)
            ok &= block_ok(ram + i, &pattern[i * 0x100]);
    } else {
        const uint id = ADD(0x41, 0x11, 0xFF, 0xFF);
        ADD(0x41, 0x12, 0xFF);
        ADD(0x41, 0x13, 0x02);
        ADD(0x41, 0x00, 0x00, 0x00);
        ADD(0x41, 0x14);
        for (uint i = 0; i < 0x40; i++)
            add(&pattern[i * 0x100], 0x100);
        ADD(0x41, 0x02, 0x00, 0x3F, 0x02);
        ADD(0x41, 0x00, 0x00, 0x40);
        ADD(0x41, 0x07);
        const uint rom = script_len;
        for (uint i = 0; i < 0x40; i++)
            add(NULL, 0x100);
        run();
        ok &= reply(id, 2) == 0xBF && reply(id, 3) == 0xB7;
        for (uint i = 0; i < 0x40; i++)
            ok &= block_ok(rom + i, &pattern[i * 0x100]);
    }
    gs_bus_stop();
    return ok;
}

static void test_device_query(void) {
    half_clock = 640; /* 188 kHz */
    gap = 200 * CYCLES_PER_US;
    gs_bus_start();
    uint8_t query[0x87];
    memset(query, 0xFF, sizeof(query));
    query[0] = 0x75;
    query[3] = rev(0x01);
    const uint card = ADD(0x81 /* memory card probe, reversed */, 0x11, 0xFF, 0xFF);
    const uint n = add(query, sizeof(query));
    const uint ps1 = add((const uint8_t[]){rev(0x81), rev(0x52), 0, 0}, 4);
    run();
    assert(script[card].ack_lost && !script[card].dat_driven);
    assert(script[ps1].ack_lost && !script[ps1].dat_driven);
    assert(!script[n].ack_lost && !script[n].first_dat_driven);
    assert(reply(n, 6) == 8);
    uint8_t sum = 0;
    for (uint i = 6; i < 0x86; i++)
        sum = (uint8_t)(sum + reply(n, i));
    for (uint i = 0; i < 8; i++)
        assert(reply(n, 7 + i) == "d3Dongle"[i]);
    assert(reply(n, 0x86) == sum);
    gs_bus_stop();
}

/* A new command instead of the rest of a block, then a console reset */
static void test_aborted(gb_cart_t *cart) {
    half_clock = 157;
    gap = 60 * CYCLES_PER_US;
    gs_bus_start();
    requested_cart = cart;
    request_count++;
    ADD(0x41, 0x00, 0x00, 0x00);
    ADD(0x41, 0x06);
    const uint first = add(NULL, 0x100);
    const uint version = ADD(0x41, 0x0F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
    ADD(0x41, 0x05);
    const uint resumed = add(NULL, 0x100);
    ADD(0x41, 0x14); /* programming, then the console is reset */
    gap = (GS_BLOCK_TIMEOUT_US + 1000u) * CYCLES_PER_US;
    const uint probe = ADD(rev(0x81), rev(0x11), 0xFF, 0xFF);
    run();
    assert(block_ok(first, &memory[0]));
    assert(!script[version].ack_lost);
    assert(reply(version, 2) == 'G' && reply(version, 3) == 'B' && reply(version, 4) == 'R');
    assert(block_ok(resumed, &memory[0x100])); /* the address survives */
    assert(script[probe].ack_lost && !script[probe].dat_driven);
    gs_bus_stop();
}

int main(void) {
    for (uint i = 0; i < sizeof(memory); i++)
        memory[i] = (uint8_t)(i * 31 + (i >> 8) * 17 + (i >> 14));
    static gb_cart_t rom, flash;
    uint8_t header[GB_HEADER_SIZE];
    memcpy(header, memory, sizeof(header));
    header[0x147] = 0x1B;
    header[0x149] = 0x03;

    mem_delay = 20 * CYCLES_PER_US;
    test_device_query();

    gb_cart_insert(&rom, header, 0x80000, false);
    test_aborted(&rom);

    /* 762 kHz as set by the disc, and with margin */
    half_clock = 157;
    gap = 60 * CYCLES_PER_US;
    assert(transfers(&rom, false));
    uint fastest = half_clock;
    for (half_clock = 100; half_clock >= 20; half_clock -= 20)
        if (transfers(&rom, false))
            fastest = half_clock;
        else
            break;
    printf("fastest working clock: %u kHz\n", 120000u / fastest);
    assert(fastest <= 80);

    half_clock = 157;
    uint shortest = 60;
    for (uint us = 40; us >= 4; us -= 4) {
        gap = us * CYCLES_PER_US;
        if (!transfers(&rom, false))
            break;
        shortest = us;
    }
    printf("shortest working gap between transactions: %u us (PSRAM access: %u us)\n", shortest, mem_delay / CYCLES_PER_US);
    assert(shortest <= 24);

    gap = 60 * CYCLES_PER_US;
    gb_cart_insert(&flash, header, GB_FLASH_SIZE, true);
    assert(transfers(&flash, true));
    puts("Game Studio bus: OK");
    return 0;
}
