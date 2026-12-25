#pragma once
/* The parts of the Pico SDK used by gs_bus.c, on top of the simulation in
 * test_bus.c. Every access to the hardware lets simulated time pass. */
#include <stdbool.h>
#include <stdint.h>

typedef unsigned int uint;

/* GPIO */
enum { GPIO_OVERRIDE_NORMAL, GPIO_OVERRIDE_INVERT, GPIO_OVERRIDE_LOW, GPIO_OVERRIDE_HIGH };
enum { GPIO_IRQ_EDGE_RISE = 8, GPIO_SLEW_RATE_FAST = 1, GPIO_DRIVE_STRENGTH_12MA = 3 };
#define IO_BANK0_GPIO0_CTRL_OEOVER_LSB 12u
#define IO_BANK0_GPIO0_CTRL_OEOVER_BITS 0x3000u
typedef struct {
    struct { volatile uint32_t status, ctrl; } io[30];
    volatile uint32_t intr[4];
} iobank0_hw_t;
iobank0_hw_t *sim_iobank0(void);
#define iobank0_hw (sim_iobank0())
static inline void hw_write_masked(volatile uint32_t *reg, uint32_t value, uint32_t mask) {
    *reg = (*reg & ~mask) | (value & mask);
}
void gpio_init(uint pin);
static inline void gpio_disable_pulls(uint pin) { (void)pin; }
static inline void gpio_set_slew_rate(uint pin, int rate) { (void)pin; (void)rate; }
static inline void gpio_set_drive_strength(uint pin, int strength) { (void)pin; (void)strength; }

/* Time */
typedef struct { volatile uint32_t timerawl; } timer_hw_t;
timer_hw_t *sim_timer(void);
#define timer_hw (sim_timer())
uint32_t time_us_32(void);
#define tight_loop_contents() ((void)time_us_32())

/* Core 1 is run by the test */
void multicore_launch_core1(void (*entry)(void));
void multicore_reset_core1(void);
static inline void multicore_lockout_victim_init(void) {}

/* PIO */
typedef struct pio_hw *PIO;
#define pio0 ((PIO)0)
typedef struct { const char *name; } pio_program_t;
typedef struct {
    int program;
    uint out_pin, set_pin, in_pin;
    bool in_right, out_right, autopush, autopull;
    uint push_bits, pull_bits;
} pio_sm_config;
enum pio_fifo_join { PIO_FIFO_JOIN_NONE, PIO_FIFO_JOIN_TX, PIO_FIFO_JOIN_RX };
enum pio_src_dest { pio_pins };
int pio_add_program(PIO pio, const pio_program_t *program);
void pio_remove_program(PIO pio, const pio_program_t *program, uint offset);
int pio_claim_unused_sm(PIO pio, bool required);
void pio_sm_unclaim(PIO pio, uint sm);
void pio_gpio_init(PIO pio, uint pin);
void pio_sm_set_pins_with_mask(PIO pio, uint sm, uint32_t values, uint32_t mask);
void pio_sm_set_pindirs_with_mask(PIO pio, uint sm, uint32_t dirs, uint32_t mask);
void pio_set_sm_mask_enabled(PIO pio, uint32_t mask, bool enabled);
void pio_enable_sm_mask_in_sync(PIO pio, uint32_t mask);
void pio_restart_sm_mask(PIO pio, uint32_t mask);
void pio_sm_clear_fifos(PIO pio, uint sm);
void pio_sm_init(PIO pio, uint sm, uint offset, const pio_sm_config *config);
bool pio_sm_is_rx_fifo_empty(PIO pio, uint sm);
bool pio_sm_is_tx_fifo_full(PIO pio, uint sm);
uint32_t pio_sm_get(PIO pio, uint sm);
void pio_sm_put(PIO pio, uint sm, uint32_t value);
void pio_sm_exec(PIO pio, uint sm, uint instruction);
static inline uint pio_encode_jmp(uint address) { return address; }
static inline uint pio_encode_set(enum pio_src_dest dest, uint value) { (void)dest; return 0x8000u | value; }
pio_sm_config sim_default_config(const pio_program_t *program, uint offset);
static inline void sm_config_set_in_pins(pio_sm_config *c, uint pin) { c->in_pin = pin; }
static inline void sm_config_set_out_pins(pio_sm_config *c, uint pin, uint count) { (void)count; c->out_pin = pin; }
static inline void sm_config_set_set_pins(pio_sm_config *c, uint pin, uint count) { (void)count; c->set_pin = pin; }
static inline void sm_config_set_in_shift(pio_sm_config *c, bool right, bool autopush, uint bits) {
    c->in_right = right; c->autopush = autopush; c->push_bits = bits;
}
static inline void sm_config_set_out_shift(pio_sm_config *c, bool right, bool autopull, uint bits) {
    c->out_right = right; c->autopull = autopull; c->pull_bits = bits;
}
static inline void sm_config_set_fifo_join(pio_sm_config *c, enum pio_fifo_join join) { (void)c; (void)join; }
