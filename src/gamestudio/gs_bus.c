/*
 * Game Studio, Core 1: SIO2 transport.
 *
 * The disc clocks 762 kHz (188 kHz for the device query), so a byte takes
 * 10.5 us, and the host waits for ACK between bytes. SEL edges are polled
 * through the latch in the GPIO block. An interrupt could come before the
 * last bytes were taken out of the FIFO.
 *
 * DAT and ACK are released until the host addresses the Game Studio. A PS1
 * never does that, so a console with 7.5 V logic does not see them driven.
 */
#include "gs_bus.h"

#include <stdatomic.h>

#include "gs_protocol.h"

#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/structs/iobank0.h"
#include "hardware/timer.h"
#include "pico/multicore.h"
#include "pico.h"
#include "pico/time.h"

#include "gamestudio_spi.pio.h"

#define GS_PIO pio0
/* A cartridge is also exchanged if the host stopped in a transaction */
#define SWAP_STALLED_US 20000u
#define CORE1_TIMEOUT_US 200000u

enum { SM_READER, SM_WRITER, SM_GATE_DAT, SM_GATE_ACK, SM_COUNT };
static uint sm[SM_COUNT];
static uint reader_offset, writer_offset, gate_offset;
static bool started;

static gb_cart_t *volatile requested_cart;
static volatile uint32_t request_count, request_done;
static volatile bool core1_stop, core1_stopped;

static inline void __time_critical_func(drive_outputs)(bool enable) {
    const uint value = enable ? GPIO_OVERRIDE_NORMAL : GPIO_OVERRIDE_LOW;
    hw_write_masked(&iobank0_hw->io[PIN_PSX_DAT].ctrl, value << IO_BANK0_GPIO0_CTRL_OEOVER_LSB,
                    IO_BANK0_GPIO0_CTRL_OEOVER_BITS);
    hw_write_masked(&iobank0_hw->io[PIN_PSX_ACK].ctrl, value << IO_BANK0_GPIO0_CTRL_OEOVER_LSB,
                    IO_BANK0_GPIO0_CTRL_OEOVER_BITS);
}

/* The latch holds the edge until it is acknowledged, IRQs are not enabled. */
#define SEL_RISE_BIT ((uint32_t)GPIO_IRQ_EDGE_RISE << (4u * (PIN_PSX_SEL % 8u)))

static inline bool __time_critical_func(sel_rose)(void) {
    return iobank0_hw->intr[PIN_PSX_SEL / 8u] & SEL_RISE_BIT;
}

static inline void __time_critical_func(sel_acknowledge)(void) {
    iobank0_hw->intr[PIN_PSX_SEL / 8u] = SEL_RISE_BIT;
}

static inline void __time_critical_func(fill_tx)(void) {
    uint8_t value;
    while (!pio_sm_is_tx_fifo_full(GS_PIO, sm[SM_WRITER]) && gs_protocol_tx(&value))
        pio_sm_put(GS_PIO, sm[SM_WRITER], (uint32_t)value << 24);
}

/* Both byte loops wait for the next selection. Replies of a block that
 * continues are queued before they start. */
static void __time_critical_func(rearm)(void) {
    const uint32_t mask = (1u << sm[SM_READER]) | (1u << sm[SM_WRITER]);
    pio_set_sm_mask_enabled(GS_PIO, mask, false);
    pio_sm_clear_fifos(GS_PIO, sm[SM_READER]);
    pio_sm_clear_fifos(GS_PIO, sm[SM_WRITER]);
    pio_restart_sm_mask(GS_PIO, mask);
    pio_sm_exec(GS_PIO, sm[SM_WRITER], pio_encode_set(pio_pins, 1)); /* ACK */
    pio_sm_exec(GS_PIO, sm[SM_READER], pio_encode_jmp(reader_offset));
    pio_sm_exec(GS_PIO, sm[SM_WRITER], pio_encode_jmp(writer_offset));
    drive_outputs(gs_protocol_in_block());
    if (gs_protocol_in_block())
        fill_tx();
    pio_enable_sm_mask_in_sync(GS_PIO, mask);
}

static void init_pins(void) {
    static const uint8_t pins[] = {PIN_PSX_SEL, PIN_PSX_CLK, PIN_PSX_CMD, PIN_PSX_DAT, PIN_PSX_ACK};
    for (uint i = 0; i < sizeof(pins); i++) {
        /* gpio_init() clears the overrides, and leaves the pin an input */
        gpio_init(pins[i]);
        gpio_disable_pulls(pins[i]);
    }

    reader_offset = (uint)pio_add_program(GS_PIO, &gs_reader_program);
    writer_offset = (uint)pio_add_program(GS_PIO, &gs_writer_program);
    gate_offset = (uint)pio_add_program(GS_PIO, &gs_gate_program);
    for (uint i = 0; i < SM_COUNT; i++)
        sm[i] = (uint)pio_claim_unused_sm(GS_PIO, true);

    const uint32_t outputs = (1u << PIN_PSX_DAT) | (1u << PIN_PSX_ACK);
    pio_sm_set_pins_with_mask(GS_PIO, sm[SM_WRITER], outputs, outputs);
    pio_sm_set_pindirs_with_mask(GS_PIO, sm[SM_WRITER], 0, outputs);
    pio_gpio_init(GS_PIO, PIN_PSX_DAT);
    pio_gpio_init(GS_PIO, PIN_PSX_ACK);
    drive_outputs(false);
    gpio_set_slew_rate(PIN_PSX_DAT, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(PIN_PSX_DAT, GPIO_DRIVE_STRENGTH_12MA);

    gs_reader_program_init(GS_PIO, sm[SM_READER], reader_offset);
    gs_writer_program_init(GS_PIO, sm[SM_WRITER], writer_offset);
    gs_gate_program_init(GS_PIO, sm[SM_GATE_DAT], gate_offset, PIN_PSX_DAT);
    gs_gate_program_init(GS_PIO, sm[SM_GATE_ACK], gate_offset, PIN_PSX_ACK);
    pio_enable_sm_mask_in_sync(GS_PIO, (1u << sm[SM_GATE_DAT]) | (1u << sm[SM_GATE_ACK]));
}

static void release_pins(void) {
    drive_outputs(false);
    uint32_t mask = 0;
    for (uint i = 0; i < SM_COUNT; i++)
        mask |= 1u << sm[i];
    pio_set_sm_mask_enabled(GS_PIO, mask, false);
    pio_sm_set_pindirs_with_mask(GS_PIO, sm[SM_WRITER], 0, (1u << PIN_PSX_DAT) | (1u << PIN_PSX_ACK));
    pio_remove_program(GS_PIO, &gs_reader_program, reader_offset);
    pio_remove_program(GS_PIO, &gs_writer_program, writer_offset);
    pio_remove_program(GS_PIO, &gs_gate_program, gate_offset);
    for (uint i = 0; i < SM_COUNT; i++)
        pio_sm_unclaim(GS_PIO, sm[i]);
}

static void __time_critical_func(core1_main)(void) {
    multicore_lockout_victim_init();

    bool selected = false; /* bytes of this transaction arrived */
    uint32_t last_byte = 0;
    sel_acknowledge();
    rearm();

    while (!core1_stop) {
        if (!pio_sm_is_rx_fifo_empty(GS_PIO, sm[SM_READER])) {
            const uint8_t byte = (uint8_t)pio_sm_get(GS_PIO, sm[SM_READER]);
            bool flush;
            const bool ours = gs_protocol_rx(byte, &flush);
            if (flush)
                pio_sm_clear_fifos(GS_PIO, sm[SM_WRITER]);
            if (ours) {
                fill_tx();
                if (!selected)
                    drive_outputs(true);
            }
            selected = true;
            last_byte = timer_hw->timerawl;
            continue;
        }

        if (sel_rose()) {
            /* The last byte was complete before the edge */
            if (!pio_sm_is_rx_fifo_empty(GS_PIO, sm[SM_READER]))
                continue;
            sel_acknowledge();
            gs_protocol_end(timer_hw->timerawl);
            rearm();
            selected = false;
            continue;
        }

        fill_tx();

        const uint32_t now = timer_hw->timerawl;
        const bool was_block = gs_protocol_in_block();
        gs_protocol_idle(now);
        bool restart = was_block && !gs_protocol_in_block();

        if (request_count != request_done && (!selected || now - last_byte > SWAP_STALLED_US)) {
            const uint32_t request = request_count;
            atomic_thread_fence(memory_order_acquire);
            restart |= gs_protocol_in_block();
            gs_protocol_set_cart(requested_cart);
            atomic_thread_fence(memory_order_release);
            request_done = request;
        }
        if (restart)
            rearm();
    }

    drive_outputs(false);
    atomic_thread_fence(memory_order_release);
    core1_stopped = true;
    while (true)
        tight_loop_contents();
}

static bool wait_core1(const volatile uint32_t *value, uint32_t expected) {
    const uint32_t start = time_us_32();
    while (*value != expected) {
        if (time_us_32() - start > CORE1_TIMEOUT_US)
            return false;
        tight_loop_contents();
    }
    atomic_thread_fence(memory_order_acquire);
    return true;
}

bool gs_bus_set_cart(gb_cart_t *cart) {
    requested_cart = cart;
    atomic_thread_fence(memory_order_release);
    const uint32_t request = request_count + 1u;
    request_count = request;
    return wait_core1(&request_done, request);
}

void gs_bus_start(void) {
    if (started)
        return;
    gs_protocol_init();
    requested_cart = NULL;
    request_count = request_done = 0;
    core1_stop = core1_stopped = false;
    init_pins();
    started = true;
    multicore_launch_core1(core1_main);
}

void gs_bus_stop(void) {
    if (!started)
        return;
    core1_stop = true;
    const uint32_t start = time_us_32();
    while (!core1_stopped && time_us_32() - start < CORE1_TIMEOUT_US)
        tight_loop_contents();
    multicore_reset_core1();
    release_pins();
    started = false;
}
