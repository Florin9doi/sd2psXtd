/*
 * PocketStation, Core 1: emulation loop and memory card port.
 *
 * The kernel answers each byte itself. A byte from the console is handed to
 * the emulated serial port only once the kernel waits for it (it clears its
 * ready flag after each /ACK, a byte delivered earlier would be lost). When
 * the kernel sets /ACK, the reply byte it loaded is pushed to the writer,
 * which then pulses ACK: the console sends the next byte only after that, so
 * it can never outrun the emulation. While the console is talking to the
 * card the CPU runs as fast as it can, otherwise at its own clock.
 *
 * SEL edges are polled through the latch in the GPIO block.
 */
#include "pks_bus.h"

#include <stdatomic.h>
#include <string.h>

#include "psram.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "hardware/structs/iobank0.h"
#include "hardware/timer.h"
#include "pico.h"
#include "pico/multicore.h"
#include "pico/time.h"

#include "pocketstation_sio.pio.h"

#define PKS_PIO pio0
#define CORE1_TIMEOUT_US 200000u
/* A frame whose first byte comes sooner than this after SEL was clocked at
 * PS2 speed (a PS2 or the PS3 adaptor probing with 81 11): a real PS1 card
 * cannot follow, the PocketStation stays silent too (see ps1_card_backend_pio). */
#define MIN_FIRST_BYTE_US 4u
/* /SEL low for longer than this: no console, the card was pulled out */
#define UNPLUGGED_US 300000u
/* ... and in one once both stay high for this long */
#define PLUGGED_US 100000u
/* A byte is delivered anyway if the kernel did not poll for it */
#define DELIVER_TIMEOUT_US 300u
/* How far the emulation may run ahead of or lag behind real time */
#define MAX_AHEAD_MS 200u
#define MAX_BEHIND_MS 20u

enum { SM_READER, SM_WRITER, SM_ACK, SM_COUNT };
static uint sm[SM_COUNT];
static uint reader_offset, writer_offset, ack_offset;
static bool started;

static volatile bool core1_stop, core1_stopped;

/* Requests from Core 0 */
static volatile uint8_t req_buttons;
static volatile bool req_docked = true;
static volatile int8_t plugged = -1; /* 1 in a console, 0 not, -1 not known yet */
static volatile uint32_t req_reset, done_reset;
static volatile uint32_t req_bench, done_bench;
static volatile int req_time[6];
static volatile uint32_t req_time_seq, done_time_seq;

/* Flash banks */
static uint8_t *const *slot_buf;
static uint32_t slot_count;
static int8_t slot_bank[16];   /* bank held by each slot, -1 = none */
static uint32_t slot_next;     /* round robin */

/* Set by Core 1 after the sector is in PSRAM, cleared by Core 0 before it
 * reads it: a write during the save sets it again. */
static volatile uint8_t dirty[PKS_SECTORS];

static pks_bus_stats_t stats;

/* ------------------------------------------------------------ flash banks */

uint8_t *__time_critical_func(pks_host_load_bank)(uint32_t bank) {
    /* Take the oldest slot: the current code bank was loaded last or used
     * through the fetch window, which is invalidated if it is evicted. */
    const uint32_t s = slot_next;
    slot_next = (slot_next + 1u) % slot_count;
    if (slot_bank[s] >= 0)
        pks_set_bank((uint32_t)slot_bank[s], NULL);
    slot_bank[s] = (int8_t)bank;
    psram_read(bank * PKS_BANK_SIZE, slot_buf[s], PKS_BANK_SIZE);
    stats.bank_loads++;
    return slot_buf[s];
}

void __time_critical_func(pks_host_sector_written)(uint32_t sector, const uint8_t *data) {
    psram_write(sector * PKS_SECTOR_SIZE, (void *)(uintptr_t)data, PKS_SECTOR_SIZE);
    atomic_thread_fence(memory_order_release);
    dirty[sector] = 1;
}

int pks_bus_take_dirty(void) {
    for (uint32_t i = 0; i < PKS_SECTORS; i++) {
        if (dirty[i]) {
            dirty[i] = 0;
            atomic_thread_fence(memory_order_acq_rel);
            return (int)i;
        }
    }
    return -1;
}

void pks_bus_mark_dirty(int sector) {
    dirty[sector] = 1;
}

bool pks_bus_has_dirty(void) {
    for (uint32_t i = 0; i < PKS_SECTORS; i++)
        if (dirty[i])
            return true;
    return false;
}

/* ---------------------------------------------------------------- the port */

#define SEL_FALL_BIT GPIO_IRQ_EDGE_FALL
#define SEL_RISE_BIT GPIO_IRQ_EDGE_RISE

/* /SEL edges are taken by an interrupt on Core 1: the loop may be busy
 * emulating for a while, the PS2-speed test needs the time of the edge. */
static volatile uint32_t sel_flags;   /* edges not handled by the loop yet */
static volatile bool sel_fast;        /* the last selection is a PS2-speed frame */

static void __time_critical_func(sel_irq)(void) {
    const uint32_t events = gpio_get_irq_event_mask(PIN_PSX_SEL) & (SEL_FALL_BIT | SEL_RISE_BIT);
    if (!events)
        return;
    gpio_acknowledge_irq(PIN_PSX_SEL, events);
    if (events & SEL_FALL_BIT) {
        /* A first byte within MIN_FIRST_BYTE_US: clocked at PS2 speed */
        const uint32_t level = pio_sm_get_rx_fifo_level(PKS_PIO, sm[SM_READER]);
        const uint32_t t0 = timer_hw->timerawl;
        bool fast = false;
        while (!fast && timer_hw->timerawl - t0 < MIN_FIRST_BYTE_US)
            fast = pio_sm_get_rx_fifo_level(PKS_PIO, sm[SM_READER]) > level;
        sel_fast = fast;
    }
    sel_flags |= events;
}

static inline uint32_t sel_edges(void) {
    return sel_flags;
}

static inline void sel_acknowledge(uint32_t bits) {
    const uint32_t s = save_and_disable_interrupts();
    sel_flags &= ~bits;
    restore_interrupts(s);
}

static void sel_irq_enable(bool enable) {
    if (enable) {
        gpio_acknowledge_irq(PIN_PSX_SEL, SEL_FALL_BIT | SEL_RISE_BIT);
        gpio_add_raw_irq_handler(PIN_PSX_SEL, sel_irq);
        gpio_set_irq_enabled(PIN_PSX_SEL, SEL_FALL_BIT | SEL_RISE_BIT, true);
        irq_set_enabled(IO_IRQ_BANK0, true);
    } else {
        gpio_set_irq_enabled(PIN_PSX_SEL, SEL_FALL_BIT | SEL_RISE_BIT, false);
        gpio_remove_raw_irq_handler(PIN_PSX_SEL, sel_irq);
    }
}

static inline bool sel_low(void) {
    return !gpio_get(PIN_PSX_SEL);
}

/* Both byte loops wait for the next selection. */
static void __time_critical_func(rearm)(void) {
    const uint32_t mask = (1u << sm[SM_READER]) | (1u << sm[SM_WRITER]) | (1u << sm[SM_ACK]);
    pio_set_sm_mask_enabled(PKS_PIO, mask, false);
    pio_restart_sm_mask(PKS_PIO, mask);
    pio_sm_exec(PKS_PIO, sm[SM_READER], pio_encode_jmp(reader_offset));
    pio_sm_exec(PKS_PIO, sm[SM_WRITER], pio_encode_set(pio_pindirs, 0));
    pio_sm_exec(PKS_PIO, sm[SM_WRITER], pio_encode_jmp(writer_offset));
    pio_sm_exec(PKS_PIO, sm[SM_ACK], pio_encode_set(pio_pindirs, 0));
    pio_sm_exec(PKS_PIO, sm[SM_ACK], pio_encode_jmp(ack_offset));
    pio_sm_clear_fifos(PKS_PIO, sm[SM_READER]);
    pio_sm_drain_tx_fifo(PKS_PIO, sm[SM_WRITER]);
    pio_interrupt_clear(PKS_PIO, 5);
    pio_enable_sm_mask_in_sync(PKS_PIO, mask);
}

static void init_pins(void) {
    static const uint8_t pins[] = {PIN_PSX_SEL, PIN_PSX_CLK, PIN_PSX_CMD, PIN_PSX_DAT, PIN_PSX_ACK};
    for (uint i = 0; i < sizeof(pins); i++) {
        gpio_init(pins[i]);
        gpio_disable_pulls(pins[i]);
    }
    /* A console or the PS3 adaptor drives /SEL and CLK high between frames;
     * with no host they read low (see UNPLUGGED_US) */
    gpio_pull_down(PIN_PSX_SEL);
    gpio_pull_down(PIN_PSX_CLK);
    reader_offset = (uint)pio_add_program(PKS_PIO, &pks_reader_program);
    writer_offset = (uint)pio_add_program(PKS_PIO, &pks_writer_program);
    ack_offset = (uint)pio_add_program(PKS_PIO, &pks_ack_program);
    for (uint i = 0; i < SM_COUNT; i++)
        sm[i] = (uint)pio_claim_unused_sm(PKS_PIO, true);
    pks_reader_program_init(PKS_PIO, sm[SM_READER], reader_offset);
    pks_writer_program_init(PKS_PIO, sm[SM_WRITER], writer_offset);
    pks_ack_program_init(PKS_PIO, sm[SM_ACK], ack_offset);
    gpio_set_slew_rate(PIN_PSX_DAT, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(PIN_PSX_DAT, GPIO_DRIVE_STRENGTH_4MA);
}

static void release_pins(void) {
    uint32_t mask = 0;
    for (uint i = 0; i < SM_COUNT; i++)
        mask |= 1u << sm[i];
    pio_set_sm_mask_enabled(PKS_PIO, mask, false);
    /* Disabled state machines keep their pin directions */
    pio_sm_exec(PKS_PIO, sm[SM_WRITER], pio_encode_set(pio_pindirs, 0));
    pio_sm_exec(PKS_PIO, sm[SM_ACK], pio_encode_set(pio_pindirs, 0));
    gpio_disable_pulls(PIN_PSX_SEL);
    gpio_disable_pulls(PIN_PSX_CLK);
    pio_remove_program(PKS_PIO, &pks_reader_program, reader_offset);
    pio_remove_program(PKS_PIO, &pks_writer_program, writer_offset);
    pio_remove_program(PKS_PIO, &pks_ack_program, ack_offset);
    for (uint i = 0; i < SM_COUNT; i++)
        pio_sm_unclaim(PKS_PIO, sm[i]);
}

/* --------------------------------------------------------------- the loop */

static void __time_critical_func(core1_main)(void) {
    multicore_lockout_victim_init();

    bool docked = true, was_docked = true;
    uint8_t buttons = 0;
    bool selected = false;   /* /SEL low for the kernel */
    bool ignore = false;     /* PS2-speed frame */
    bool have_rx = false, acked_any = false;
    uint8_t rx = 0;
    uint32_t rx_time = 0, frame_index = 0;
    bool awaiting_ack = false; /* a byte was delivered, its /ACK not sent */

    int32_t owed = 0; /* cycles the emulation is behind real time */
    uint32_t last = timer_hw->timerawl;
    uint32_t hz = 0, hz_q16 = 0, frac = 0; /* cycles per us, 16.16 */
    int32_t max_behind = 0, max_ahead = 0;
    uint32_t stat_start = last, busy_us = 0, active_us = 0;
    uint64_t stat_instr = pks_instructions();

    sel_irq_enable(true);
    sel_acknowledge(SEL_FALL_BIT | SEL_RISE_BIT);
    rearm();

    bool sel_was_low = false, high_seen = false;
    uint32_t sel_low_since = 0, high_since = 0;

    while (!core1_stop) {
        /* In a console? It keeps /SEL and CLK high between frames, which
         * hold /SEL low for milliseconds only. Both are pulled down; loose,
         * they might still read high for a moment. */
        {
            const uint32_t t = timer_hw->timerawl;
            const bool idle_high = !sel_low() && gpio_get(PIN_PSX_CLK);
            if (idle_high) {
                sel_was_low = false;
                if (!high_seen) {
                    high_seen = true;
                    high_since = t;
                } else if (t - high_since > PLUGGED_US) {
                    plugged = 1;
                }
            } else {
                high_seen = false;
                if (!sel_was_low) {
                    sel_was_low = true;
                    sel_low_since = t;
                } else if (t - sel_low_since > UNPLUGGED_US) {
                    plugged = 0;
                }
            }
        }

        /* Requests */
        if (req_buttons != buttons) {
            buttons = req_buttons;
            pks_set_buttons(buttons);
        }
        if (req_reset != done_reset) {
            done_reset = req_reset;
            pks_power_on();
            pks_set_docked(docked);
        }
        if (req_bench != done_bench) {
            done_bench = req_bench;
            pks_power_on();
            pks_set_docked(docked);
            const uint64_t i0 = pks_instructions();
            const uint32_t t0 = timer_hw->timerawl;
            uint32_t cycles = 0;
            while (cycles < 4000000u)
                cycles += pks_run(4096, 0);
            stats.bench_us = timer_hw->timerawl - t0;
            stats.bench_cycles = cycles;
            stats.bench_instructions = (uint32_t)(pks_instructions() - i0);
            last = timer_hw->timerawl;
            owed = 0;
        }
        /* The kernel sets 1999-01-01 during a cold start */
        if (req_time_seq != done_time_seq && !selected && !have_rx && pks_uptime_cycles() >= pks_clock_hz()) {
            atomic_thread_fence(memory_order_acquire);
            const int seq = (int)req_time_seq;
            const bool ok = pks_set_time(req_time[0], req_time[1], req_time[2], req_time[3], req_time[4], req_time[5]);
            stats.time_result = ok ? 1 : -1;
            done_time_seq = (uint32_t)seq;
            /* A selection that began meanwhile is dropped; the console retries. */
            sel_acknowledge(SEL_FALL_BIT | SEL_RISE_BIT);
            rearm();
            last = timer_hw->timerawl;
            owed = 0;
        }
        docked = req_docked;
        if (docked != was_docked) {
            was_docked = docked;
            if (selected) {
                pks_sio_select(false);
                selected = false;
            }
            have_rx = false;
            rearm();
            pks_set_docked(docked);
        }

        /* The port */
        if (docked) {
            const uint32_t edges = sel_edges();
            /* The loop may notice the selection late, after its first byte:
             * the reader only runs while selected, so that byte is ours. */
            if ((edges & SEL_FALL_BIT) && !selected && !have_rx) {
                sel_acknowledge(SEL_FALL_BIT);
                if (sel_low()) {
                    selected = true;
                    /* A PS2-speed frame gets no reply and no /ACK, and the
                     * kernel does not see it */
                    ignore = sel_fast;
                    acked_any = false;
                    frame_index = 0;
                    awaiting_ack = false;
                    if (!ignore)
                        pks_sio_select(true);
                }
            }
            if (!have_rx && !pio_sm_is_rx_fifo_empty(PKS_PIO, sm[SM_READER])) {
                rx = (uint8_t)(pio_sm_get(PKS_PIO, sm[SM_READER]) >> 24);
                rx_time = timer_hw->timerawl;
                have_rx = selected && !ignore;
            }
            /* Once the kernel polls, or anyway if it waits for the interrupt
             * of the first byte (an unread byte survives its clearing of the
             * previous one, see pks_sio_deliver) */
            if (have_rx && (pks_sio_waiting() || timer_hw->timerawl - rx_time > DELIVER_TIMEOUT_US)) {
                pks_sio_deliver(rx);
                have_rx = false;
                awaiting_ack = true;
            }
            if ((edges & SEL_RISE_BIT) && !sel_low()) {
                /* The end: a byte the kernel has not taken yet (the last
                 * one, which gets no /ACK) is dropped, so that it does not
                 * arrive after the selection, in the middle of whatever
                 * the kernel does next (after a write: the flash). */
                while (!pio_sm_is_rx_fifo_empty(PKS_PIO, sm[SM_READER]))
                    (void)pio_sm_get(PKS_PIO, sm[SM_READER]);
                have_rx = false;
            }
            if ((edges & SEL_RISE_BIT) && !have_rx && pio_sm_is_rx_fifo_empty(PKS_PIO, sm[SM_READER])) {
                sel_acknowledge(SEL_RISE_BIT);
                if (!sel_low() || !selected) {
                    if (selected) {
                        pks_sio_select(false);
                        if (acked_any)
                            stats.transfers++;
                    }
                    selected = false;
                    rearm();
                }
            }
            if (pks_ack_pending()) {
                const int tx = pks_take_ack();
                /* A reply queued after the selection ended would be clocked
                 * out in the next one, a controller poll. */
                /* Only for a byte of this selection: the kernel may still be
                 * finishing the last command when the next one starts. */
                if (selected && sel_low() && awaiting_ack) {
                    awaiting_ack = false;
                    pio_sm_put(PKS_PIO, sm[SM_WRITER], tx < 0 ? 0u : (~(uint32_t)tx & 0xFFu));
                    const uint32_t us = timer_hw->timerawl - rx_time;
                    if (us > stats.max_ack_us) {
                        stats.max_ack_us = us;
                        stats.max_ack_index = frame_index;
                        stats.max_ack_byte = rx;
                    }
                    if (us > 100u)
                        stats.slow_acks++;
                    frame_index++;
                    acked_any = true;
                    stats.bytes++;
                }
            }
        }

        /* Time */
        const uint32_t now = timer_hw->timerawl;
        if (pks_clock_hz() != hz) {
            hz = pks_clock_hz();
            hz_q16 = (uint32_t)(((uint64_t)hz << 16) / 1000000u);
            max_behind = (int32_t)(hz / 1000u * MAX_BEHIND_MS);
            max_ahead = -(int32_t)(hz / 1000u * MAX_AHEAD_MS);
        }
        uint32_t elapsed = now - last;
        last = now;
        if (elapsed > 10000u)
            elapsed = 10000u;
        frac += elapsed * hz_q16;
        owed += (int32_t)(frac >> 16);
        frac &= 0xFFFFu;
        if (owed > max_behind)
            owed = max_behind;
        if (owed < max_ahead)
            owed = max_ahead;

        const bool active = selected || have_rx;
        if (active) {
            owed -= (int32_t)pks_run(32, PKS_EVENT_ACK | PKS_EVENT_POLL);
            busy_us += timer_hw->timerawl - now;
            active_us += timer_hw->timerawl - now;
        } else if (owed >= 512) {
            /* In batches: a call costs more than an idle slice */
            owed -= (int32_t)pks_run(owed > 4096 ? 4096u : (uint32_t)owed, PKS_EVENT_ACK);
            busy_us += timer_hw->timerawl - now;
        }

        if (now - stat_start >= 1000000u) {
            const uint64_t instr = pks_instructions();
            stats.mips_x100 = (uint32_t)((instr - stat_instr) * 100u / (now - stat_start));
            stats.load_percent = busy_us / ((now - stat_start) / 100u);
            stats.active_percent = active_us / ((now - stat_start) / 100u);
            active_us = 0;
            stat_instr = instr;
            stat_start = now;
            busy_us = 0;
        }
    }

    sel_irq_enable(false);
    atomic_thread_fence(memory_order_release);
    core1_stopped = true;
    while (true)
        tight_loop_contents();
}

/* --------------------------------------------------------------- Core 0 */

void pks_bus_start(const uint8_t *bios, uint8_t *const *slots, uint32_t count) {
    if (started)
        return;
    slot_buf = slots;
    slot_count = count > 16u ? 16u : count;
    memset(slot_bank, -1, sizeof(slot_bank));
    slot_next = 0;
    memset((void *)dirty, 0, sizeof(dirty));
    memset(&stats, 0, sizeof(stats));
    req_buttons = 0;
    plugged = -1;
    req_docked = true;
    req_reset = done_reset = 0;

    pks_init(bios);
    pks_set_docked(true);

    core1_stop = core1_stopped = false;
    init_pins();
    started = true;
    multicore_launch_core1(core1_main);
}

void pks_bus_stop(void) {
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

void pks_bus_set_buttons(uint8_t buttons) {
    req_buttons = buttons;
}

int pks_bus_plugged(void) {
    return plugged;
}

void pks_bus_set_docked(bool docked) {
    req_docked = docked;
}

void pks_bus_reset(void) {
    req_reset++;
}

void pks_bus_set_time(int year, int month, int day, int hour, int minute, int second) {
    req_time[0] = year;
    req_time[1] = month;
    req_time[2] = day;
    req_time[3] = hour;
    req_time[4] = minute;
    req_time[5] = second;
    stats.time_result = 0;
    atomic_thread_fence(memory_order_release);
    req_time_seq++;
}

int pks_bus_wait_time(uint32_t timeout_us) {
    const uint32_t start = time_us_32();
    while (done_time_seq != req_time_seq) {
        if (time_us_32() - start > timeout_us)
            return 0;
        sleep_ms(5);
    }
    return stats.time_result;
}

void pks_bus_bench(void) {
    req_bench++;
}

void pks_bus_get_stats(pks_bus_stats_t *out) {
    *out = stats;
}
