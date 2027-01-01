/*
 * PocketStation emulation: ARM7TDMI interpreter and the hardware around it.
 * Ported from PCSX2 (https://github.com/Florin9doi/pcsx2: CDVD/Mecha/ARM7.cpp,
 * SIO/Memcard/PocketStationDevice.cpp, GPL-3.0+), see pks.h. One translation
 * unit, so that the memory accesses of the interpreter are inlined. On the
 * device it runs from RAM on Core 1.
 */
#include "pks.h"

#include <string.h>

/* On the device the linker script keeps all of this file (code and tables)
 * in RAM, see memmap_custom.ld. */
#define PKS_FN(name) name

#define LIKELY(x)   __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t s8;
typedef int32_t s32;
typedef uint64_t u64;
typedef int64_t s64;

/* ------------------------------------------------------------------ state */

enum {
    MODE_USR = 0x10,
    MODE_FIQ = 0x11,
    MODE_IRQ = 0x12,
    MODE_SVC = 0x13,
    MODE_ABT = 0x17,
    MODE_UND = 0x1B,
    MODE_SYS = 0x1F,
};

#define FLAG_N (1u << 31)
#define FLAG_Z (1u << 30)
#define FLAG_C (1u << 29)
#define FLAG_V (1u << 28)
#define FLAG_I (1u << 7)
#define FLAG_F (1u << 6)
#define FLAG_T (1u << 5)

enum { BANK_USR, BANK_FIQ, BANK_IRQ, BANK_SVC, BANK_ABT, BANK_UND };

#define INT_FIQ_MASK ((1u << 6) | (1u << 13))
#define INT_COM      (1u << 6)
#define INT_RTC      (1u << 9)
#define INT_DOCK     (1u << 11)
#define INT_WAKEUP   ((1u << 0) | (1u << 9) | (1u << 10) | (1u << 11))

typedef struct {
    u32 reload, count, mode, prescale;
} pks_timer_t;

static struct {
    /* CPU */
    u32 r[16];
    u32 cpsr;
    u32 spsr[6];
    u32 bank_r13[6];
    u32 bank_r14[6];
    u32 fiq_r8_12[5];
    u32 usr_r8_12[5];
    bool irq_line, fiq_line;
    bool int_pending; /* an enabled interrupt line is high */
    bool idle;
    bool io_touched;       /* an I/O register was read since the last loop check */
    u32 idle_loop_pc;      /* start of a loop known to wait for an interrupt */
    u32 busy_loop_pc;      /* start of a loop known not to */
    u32 extra_cycles;
    u64 instructions;

    /* Instruction fetch window */
    const u8 *fetch_base; /* host address of fetch_lo */
    u32 fetch_lo, fetch_len;

    /* memory */
    const u8 *bios;
    u8 *bank[PKS_NUM_BANKS];
    u8 ram[PKS_RAM_SIZE] __attribute__((aligned(4)));
    u8 extra_flash[0x100] __attribute__((aligned(4)));

    /* memory control */
    u32 f_ctrl, f_bank_flg;
    u32 f_bank_val[16];
    s8 virt_map[16]; /* virtual bank -> physical bank, -1 = unmapped */
    u32 f_wait1, f_wait2;
    u32 flash_unlock; /* 0-2: steps of the unlock sequence, 3: unlocked */
    s32 flash_sector;
    u32 flash_written;
    u8 flash_page[PKS_SECTOR_SIZE] __attribute__((aligned(4)));

    /* interrupts */
    u32 int_latch, int_mask;
    u8 buttons;
    bool docked;
    bool com_irq_level;

    /* timers and clock */
    pks_timer_t timers[3];
    u32 clk_mode, clk_ready_delay, clock_hz;
    bool halted;

    /* RTC, BCD */
    u32 rtc_mode, rtc_adjust_writes;
    bool select_pending;   /* /SEL low, not shown to the kernel yet */
    int rx_queued;         /* byte delivered while the selection is pending, or -1 */
    u32 deselect_uptime;
    u8 rtc_sec, rtc_min, rtc_hour, rtc_dow, rtc_day, rtc_month, rtc_year;
    u32 rtc_sub;  /* 32768 Hz ticks within the second */
    u32 rtc_frac; /* remainder of CPU cycles -> 32768 Hz ticks, in 1/32768 cycles */

    /* serial port */
    u32 com_mode, com_ctrl1, com_stat1, com_stat2;
    u8 com_rx, com_tx;
    bool selected;
    bool polled;
    u32 events;
    int ack_tx;

    /* LCD, ports, sound, infrared */
    u32 lcd_mode, lcd_cal;
    u32 vram[32];
    u32 iop_ctrl, iop_data, dac_ctrl, dac_data, batt_ctrl, irda_mode, irda_data;
    u32 screen_version;
    u32 uptime_cycles;
} pk;

static u16 cond_lut[16];

static void update_interrupts(void);
static void raise_interrupt(u32 bits);
static u32 io_read(u32 addr);
static void io_write(u32 addr, u32 value);
static void flash_write(u32 addr, u16 value);

/* ------------------------------------------------------------------ helpers */

static inline u32 rotr(u32 v, u32 n) {
    n &= 31;
    return n ? (v >> n) | (v << (32 - n)) : v;
}

static inline u32 popcount16(u32 v) {
    v = v - ((v >> 1) & 0x5555u);
    v = (v & 0x3333u) + ((v >> 2) & 0x3333u);
    v = (v + (v >> 4)) & 0x0F0Fu;
    return (v + (v >> 8)) & 0x1Fu;
}

/* All callers pass aligned addresses into word aligned buffers: the
 * Cortex-M0+ has no unaligned loads. */
static inline u32 load32(const u8 *p) {
    return *(const u32 *)__builtin_assume_aligned(p, 4);
}

static inline u16 load16(const u8 *p) {
    return *(const u16 *)__builtin_assume_aligned(p, 2);
}

static u8 to_bcd(int v) {
    return (u8)(((v / 10) % 10) << 4 | (v % 10));
}

static int from_bcd(u8 v) {
    return (v >> 4) * 10 + (v & 0x0F);
}

/* ------------------------------------------------------------------ memory */

static void invalidate_fetch(void) {
    pk.fetch_len = 0;
    pk.fetch_lo = 0xFFFFFFFFu;
    pk.idle_loop_pc = pk.busy_loop_pc = 0xFFFFFFFFu;
}

static u8 *PKS_FN(load_bank)(u32 p) {
    u8 *data = pks_host_load_bank(p);
    pk.bank[p] = data;
    return data;
}

static inline u8 *bank_ptr(u32 p) {
    u8 *b = pk.bank[p];
    return LIKELY(b != NULL) ? b : load_bank(p);
}

static void update_virtual_map(void) {
    /* F_BANK_VAL is indexed by the physical bank and holds the virtual one. */
    memset(pk.virt_map, -1, sizeof(pk.virt_map));
    invalidate_fetch();
    if (!(pk.f_ctrl & 2))
        return;
    for (u32 p = 0; p < 16; p++) {
        if (!(pk.f_bank_flg & (1u << p)))
            continue;
        const u32 v = pk.f_bank_val[p] & 0xF;
        if (pk.virt_map[v] >= 0) {
            /* Two blocks at one address: the hardware rejects the whole mapping. */
            pk.f_ctrl &= ~2u;
            memset(pk.virt_map, -1, sizeof(pk.virt_map));
            return;
        }
        pk.virt_map[v] = (s8)p;
    }
}

static u32 PKS_FN(read32_slow)(u32 addr) {
    switch (addr >> 24) {
        case 0x02: {
            if (addr >= 0x02020000u)
                return 0;
            const s8 p = pk.virt_map[(addr >> 13) & 0xF];
            if (p < 0)
                return 0;
            return load32(bank_ptr((u32)p) + (addr & 0x1FFC));
        }
        case 0x04:
            return load32(pk.bios + (addr & (PKS_BIOS_SIZE - 4)));
        case 0x08:
            return load32(bank_ptr((addr >> 13) & 0xF) + (addr & 0x1FFC));
        case 0x06:
        case 0x0A:
        case 0x0B:
        case 0x0C:
        case 0x0D:
            return io_read(addr & ~3u);
        default:
            return 0;
    }
}

static inline u32 read32(u32 addr) {
    if ((addr >> 24) == 0) {
        if (pk.f_ctrl & 1)
            return load32(pk.ram + (addr & (PKS_RAM_SIZE - 4)));
        return load32(pk.bios + (addr & (PKS_BIOS_SIZE - 4)));
    }
    return read32_slow(addr);
}

static inline u32 read16(u32 addr) {
    if ((addr >> 24) == 0 && (pk.f_ctrl & 1))
        return load16(pk.ram + (addr & (PKS_RAM_SIZE - 2)));
    return (u16)(read32(addr) >> ((addr & 2) * 8));
}

static inline u32 read8(u32 addr) {
    if ((addr >> 24) == 0 && (pk.f_ctrl & 1))
        return pk.ram[addr & (PKS_RAM_SIZE - 1)];
    return (u8)(read32(addr) >> ((addr & 3) * 8));
}

static void PKS_FN(write_vram)(u32 addr, u32 value, u32 mask) {
    u32 *row = &pk.vram[(addr >> 2) & 31];
    *row = (*row & ~mask) | (value & mask);
    pk.screen_version++;
}

static void PKS_FN(write_slow)(u32 addr, u32 value, u32 size) {
    switch (addr >> 24) {
        case 0x08:
            if (size == 4) {
                flash_write(addr & ~3u, (u16)value);
                flash_write((addr & ~3u) + 2, (u16)(value >> 16));
            } else if (size == 2) {
                flash_write(addr & ~1u, (u16)value);
            }
            return;
        case 0x0D:
            if ((addr & 0xFFFFFF80u) == 0x0D000100u && size != 4) {
                const u32 shift = (addr & (size == 2 ? 2u : 3u)) * 8;
                const u32 mask = (size == 2 ? 0xFFFFu : 0xFFu) << shift;
                write_vram(addr, value << shift, mask);
                return;
            }
            /* fall through */
        case 0x06:
        case 0x0A:
        case 0x0B:
        case 0x0C:
            if (size == 4)
                io_write(addr & ~3u, value);
            else if (size == 2)
                io_write(addr & ~3u, (value & 0xFFFFu) << ((addr & 2) * 8));
            else
                io_write(addr & ~3u, (value & 0xFFu) << ((addr & 3) * 8));
            return;
        default:
            return;
    }
}

static inline void write32(u32 addr, u32 value) {
    if ((addr >> 24) == 0) {
        *(u32 *)__builtin_assume_aligned(pk.ram + (addr & (PKS_RAM_SIZE - 4)), 4) = value;
        return;
    }
    write_slow(addr & ~3u, value, 4);
}

static inline void write16(u32 addr, u32 value) {
    if ((addr >> 24) == 0) {
        *(u16 *)__builtin_assume_aligned(pk.ram + (addr & (PKS_RAM_SIZE - 2)), 2) = (u16)value;
        return;
    }
    write_slow(addr & ~1u, value, 2);
}

static inline void write8(u32 addr, u32 value) {
    if ((addr >> 24) == 0) {
        pk.ram[addr & (PKS_RAM_SIZE - 1)] = (u8)value;
        return;
    }
    write_slow(addr, value, 1);
}

/* Sets up the fetch window around addr, returns false if it is not memory. */
static bool PKS_FN(fetch_setup)(u32 addr) {
    const u8 *base = NULL;
    u32 size = 0;
    switch (addr >> 24) {
        case 0x00:
            if (pk.f_ctrl & 1) {
                base = pk.ram;
                size = PKS_RAM_SIZE;
            } else {
                base = pk.bios;
                size = PKS_BIOS_SIZE;
            }
            break;
        case 0x04:
            base = pk.bios;
            size = PKS_BIOS_SIZE;
            break;
        case 0x02: {
            if (addr >= 0x02020000u)
                return false;
            const s8 p = pk.virt_map[(addr >> 13) & 0xF];
            if (p < 0)
                return false;
            base = bank_ptr((u32)p);
            size = PKS_BANK_SIZE;
            break;
        }
        case 0x08:
            base = bank_ptr((addr >> 13) & 0xF);
            size = PKS_BANK_SIZE;
            break;
        default:
            return false;
    }
    pk.fetch_lo = addr & ~(size - 1);
    pk.fetch_base = base;
    pk.fetch_len = size;
    return true;
}

static inline u32 fetch32(u32 addr) {
    const u32 off = addr - pk.fetch_lo;
    if (LIKELY(off < pk.fetch_len))
        return load32(pk.fetch_base + off);
    if (fetch_setup(addr))
        return load32(pk.fetch_base + (addr - pk.fetch_lo));
    return read32(addr);
}

static inline u32 fetch16(u32 addr) {
    const u32 off = addr - pk.fetch_lo;
    if (LIKELY(off < pk.fetch_len))
        return load16(pk.fetch_base + off);
    if (fetch_setup(addr))
        return load16(pk.fetch_base + (addr - pk.fetch_lo));
    return (u16)(read32(addr) >> ((addr & 2) * 8));
}

static void PKS_FN(flash_write)(u32 addr, u16 value) {
    /* Writing a sector: F_WAIT2 = 21h (or 41h for the extra flash), the unlock
     * sequence, then 64 halfwords. */
    const u32 offset = addr & (PKS_FLASH_SIZE - 1);
    if (!(pk.f_wait2 & 1))
        return;

    if (pk.flash_unlock < 3) {
        static const u32 unlock_addr[3] = {0x55AA, 0x2A54, 0x55AA};
        static const u8 unlock_data[3] = {0xAA, 0x55, 0xA0};
        if (offset == unlock_addr[pk.flash_unlock] && (value & 0xFF) == unlock_data[pk.flash_unlock])
            pk.flash_unlock++;
        else
            pk.flash_unlock = 0;
        pk.flash_sector = -1;
        pk.flash_written = 0;
        return;
    }

    if (pk.f_wait2 & 0x40) {
        if (offset < sizeof(pk.extra_flash) - 1) {
            pk.extra_flash[offset] = (u8)value;
            pk.extra_flash[offset + 1] = (u8)(value >> 8);
        }
        return;
    }

    if (!(pk.f_wait2 & 0x20))
        return;

    const u32 sector = offset / PKS_SECTOR_SIZE;
    if (pk.flash_sector != (s32)sector) {
        pk.flash_sector = (s32)sector;
        pk.flash_written = 0;
        memcpy(pk.flash_page, bank_ptr(offset >> 13) + (offset & 0x1F80), PKS_SECTOR_SIZE);
    }

    pk.flash_page[offset & (PKS_SECTOR_SIZE - 1)] = (u8)value;
    pk.flash_page[(offset + 1) & (PKS_SECTOR_SIZE - 1)] = (u8)(value >> 8);
    pk.flash_written += 2;
    if (pk.flash_written >= PKS_SECTOR_SIZE) {
        u8 *dst = bank_ptr(offset >> 13) + (offset & 0x1F80);
        memcpy(dst, pk.flash_page, PKS_SECTOR_SIZE);
        pks_host_sector_written(sector, dst);
        pk.flash_unlock = 0;
        pk.flash_sector = -1;
        pk.flash_written = 0;
    }
}

/* ------------------------------------------------------------- CPU helpers */

static int bank_of(u32 mode) {
    switch (mode & 0x1F) {
        case MODE_FIQ: return BANK_FIQ;
        case MODE_IRQ: return BANK_IRQ;
        case MODE_SVC: return BANK_SVC;
        case MODE_ABT: return BANK_ABT;
        case MODE_UND: return BANK_UND;
        default: return BANK_USR;
    }
}

static inline void update_int_pending(void) {
    pk.int_pending = (pk.fiq_line && !(pk.cpsr & FLAG_F)) || (pk.irq_line && !(pk.cpsr & FLAG_I));
}

static void PKS_FN(switch_mode)(u32 new_mode) {
    const int old_bank = bank_of(pk.cpsr);
    const int new_bank = bank_of(new_mode);
    if (old_bank != new_bank) {
        pk.bank_r13[old_bank] = pk.r[13];
        pk.bank_r14[old_bank] = pk.r[14];
        if (old_bank == BANK_FIQ) {
            for (int i = 0; i < 5; i++) {
                pk.fiq_r8_12[i] = pk.r[8 + i];
                pk.r[8 + i] = pk.usr_r8_12[i];
            }
        } else if (new_bank == BANK_FIQ) {
            for (int i = 0; i < 5; i++) {
                pk.usr_r8_12[i] = pk.r[8 + i];
                pk.r[8 + i] = pk.fiq_r8_12[i];
            }
        }
        pk.r[13] = pk.bank_r13[new_bank];
        pk.r[14] = pk.bank_r14[new_bank];
    }
    pk.cpsr = (pk.cpsr & ~0x1Fu) | (new_mode & 0x1F);
}

static void PKS_FN(set_cpsr)(u32 value) {
    if ((value & 0x1F) != (pk.cpsr & 0x1F))
        switch_mode(value & 0x1F);
    pk.cpsr = value;
    update_int_pending();
}

static inline bool has_spsr(void) {
    return bank_of(pk.cpsr) != BANK_USR;
}

static void PKS_FN(exception)(u32 vector, u32 mode, u32 return_addr, bool disable_fiq) {
    const u32 old_cpsr = pk.cpsr;
    switch_mode(mode);
    pk.spsr[bank_of(mode)] = old_cpsr;
    pk.r[14] = return_addr;
    pk.cpsr &= ~FLAG_T;
    pk.cpsr |= FLAG_I;
    if (disable_fiq)
        pk.cpsr |= FLAG_F;
    pk.r[15] = vector;
    update_int_pending();
}

static inline void branch_exchange(u32 addr) {
    if (addr & 1) {
        pk.cpsr |= FLAG_T;
        pk.r[15] = addr & ~1u;
    } else {
        pk.cpsr &= ~FLAG_T;
        pk.r[15] = addr & ~3u;
    }
}

static inline bool check_cond(u32 cond) {
    return (cond_lut[cond] >> (pk.cpsr >> 28)) & 1;
}

static inline void set_nz(u32 result) {
    u32 c = pk.cpsr & ~(FLAG_N | FLAG_Z);
    c |= result & FLAG_N;
    if (result == 0)
        c |= FLAG_Z;
    pk.cpsr = c;
}

static inline void set_nzc(u32 result, u32 carry) {
    u32 c = pk.cpsr & ~(FLAG_N | FLAG_Z | FLAG_C);
    c |= result & FLAG_N;
    if (result == 0)
        c |= FLAG_Z;
    if (carry)
        c |= FLAG_C;
    pk.cpsr = c;
}

static inline u32 alu_add_flags(u32 a, u32 b, u32 carry_in) {
    const u32 result = a + b + carry_in;
    const u32 carry = carry_in ? (result <= a) : (result < a);
    u32 c = pk.cpsr & ~(FLAG_N | FLAG_Z | FLAG_C | FLAG_V);
    c |= result & FLAG_N;
    if (result == 0)
        c |= FLAG_Z;
    if (carry)
        c |= FLAG_C;
    c |= ((~(a ^ b) & (a ^ result)) >> 3) & FLAG_V;
    pk.cpsr = c;
    return result;
}

/* a - b - !carry_in, carry = no borrow */
static inline u32 alu_sub_flags(u32 a, u32 b, u32 carry_in) {
    const u32 result = a - b - (carry_in ^ 1);
    const u32 carry = carry_in ? (a >= b) : (a > b);
    u32 c = pk.cpsr & ~(FLAG_N | FLAG_Z | FLAG_C | FLAG_V);
    c |= result & FLAG_N;
    if (result == 0)
        c |= FLAG_Z;
    if (carry)
        c |= FLAG_C;
    c |= (((a ^ b) & (a ^ result)) >> 3) & FLAG_V;
    pk.cpsr = c;
    return result;
}

static inline u32 shift_imm(u32 value, u32 type, u32 amount, u32 *carry) {
    switch (type) {
        case 0: /* LSL */
            if (amount == 0)
                return value;
            *carry = (value >> (32 - amount)) & 1;
            return value << amount;
        case 1: /* LSR, #0 means #32 */
            if (amount == 0) {
                *carry = value >> 31;
                return 0;
            }
            *carry = (value >> (amount - 1)) & 1;
            return value >> amount;
        case 2: /* ASR, #0 means #32 */
            if (amount == 0) {
                *carry = value >> 31;
                return (value & 0x80000000u) ? 0xFFFFFFFFu : 0;
            }
            *carry = (value >> (amount - 1)) & 1;
            return (u32)((s32)value >> amount);
        default: /* ROR, #0 means RRX */
            if (amount == 0) {
                const u32 old_c = *carry;
                *carry = value & 1;
                return (value >> 1) | (old_c << 31);
            }
            *carry = (value >> (amount - 1)) & 1;
            return rotr(value, amount);
    }
}

static u32 PKS_FN(shift_reg)(u32 value, u32 type, u32 amount, u32 *carry) {
    amount &= 0xFF;
    if (amount == 0)
        return value;
    switch (type) {
        case 0: /* LSL */
            if (amount < 32) {
                *carry = (value >> (32 - amount)) & 1;
                return value << amount;
            }
            *carry = (amount == 32) ? (value & 1) : 0;
            return 0;
        case 1: /* LSR */
            if (amount < 32) {
                *carry = (value >> (amount - 1)) & 1;
                return value >> amount;
            }
            *carry = (amount == 32) ? (value >> 31) : 0;
            return 0;
        case 2: /* ASR */
            if (amount < 32) {
                *carry = (value >> (amount - 1)) & 1;
                return (u32)((s32)value >> amount);
            }
            *carry = value >> 31;
            return (value & 0x80000000u) ? 0xFFFFFFFFu : 0;
        default: /* ROR */
            amount &= 31;
            if (amount == 0) {
                *carry = value >> 31;
                return value;
            }
            *carry = (value >> (amount - 1)) & 1;
            return rotr(value, amount);
    }
}

static inline u32 read_rotated32(u32 addr) {
    return rotr(read32(addr & ~3u), (addr & 3) * 8);
}

static inline u32 read_rotated16(u32 addr) {
    const u32 v = read16(addr & ~1u);
    return (addr & 1) ? rotr(v, 8) : v;
}

static inline u32 read_signed16(u32 addr) {
    if (addr & 1)
        return (u32)(s32)(int8_t)read8(addr);
    return (u32)(s32)(int16_t)read16(addr);
}

/* --------------------------------------------------------------------- ARM */

/* The instruction handlers return true if they wrote the PC. During execution
 * r[15] is the address of the instruction + 8. */

static bool PKS_FN(arm_data_processing)(u32 op, u32 cur) {
    const u32 opcode = (op >> 21) & 0xF;
    const bool s = (op & 0x00100000) != 0;
    const u32 rn = (op >> 16) & 0xF;
    const u32 rd = (op >> 12) & 0xF;

    u32 carry = (pk.cpsr >> 29) & 1;
    const u32 c_in = carry;
    u32 op2, rn_value;
    if (op & 0x02000000) {
        const u32 rot = ((op >> 8) & 0xF) * 2;
        op2 = rotr(op & 0xFF, rot);
        if (rot != 0)
            carry = op2 >> 31;
        rn_value = pk.r[rn];
    } else {
        const u32 rm = op & 0xF;
        const u32 type = (op >> 5) & 3;
        if (op & 0x10) {
            /* Register specified shift: the PC reads one instruction further. */
            const u32 rs_value = pk.r[(op >> 8) & 0xF];
            const u32 rm_value = (rm == 15) ? cur + 12 : pk.r[rm];
            op2 = shift_reg(rm_value, type, rs_value, &carry);
            rn_value = (rn == 15) ? cur + 12 : pk.r[rn];
            pk.extra_cycles++;
        } else {
            const u32 amount = (op >> 7) & 0x1F;
            if (type == 0 && amount == 0)
                op2 = pk.r[rm];
            else
                op2 = shift_imm(pk.r[rm], type, amount, &carry);
            rn_value = pk.r[rn];
        }
    }

    u32 result;
    if (s) {
        switch (opcode) {
            case 0x0: result = rn_value & op2; set_nzc(result, carry); break;
            case 0x1: result = rn_value ^ op2; set_nzc(result, carry); break;
            case 0x2: result = alu_sub_flags(rn_value, op2, 1); break;
            case 0x3: result = alu_sub_flags(op2, rn_value, 1); break;
            case 0x4: result = alu_add_flags(rn_value, op2, 0); break;
            case 0x5: result = alu_add_flags(rn_value, op2, c_in); break;
            case 0x6: result = alu_sub_flags(rn_value, op2, c_in); break;
            case 0x7: result = alu_sub_flags(op2, rn_value, c_in); break;
            case 0x8: set_nzc(rn_value & op2, carry); goto test;
            case 0x9: set_nzc(rn_value ^ op2, carry); goto test;
            case 0xA: alu_sub_flags(rn_value, op2, 1); goto test;
            case 0xB: alu_add_flags(rn_value, op2, 0); goto test;
            case 0xC: result = rn_value | op2; set_nzc(result, carry); break;
            case 0xD: result = op2; set_nzc(result, carry); break;
            case 0xE: result = rn_value & ~op2; set_nzc(result, carry); break;
            default: result = ~op2; set_nzc(result, carry); break;
        }
        if (rd == 15) {
            if (has_spsr()) {
                set_cpsr(pk.spsr[bank_of(pk.cpsr)]);
                pk.r[15] = result & ((pk.cpsr & FLAG_T) ? ~1u : ~3u);
            } else {
                pk.r[15] = result & ~3u;
            }
            return true;
        }
        pk.r[rd] = result;
        return false;
    test:
        /* TSTP and friends (ARMv2 leftovers): copy SPSR. */
        if (rd == 15 && has_spsr())
            set_cpsr(pk.spsr[bank_of(pk.cpsr)]);
        return false;
    }

    switch (opcode) {
        case 0x0: result = rn_value & op2; break;
        case 0x1: result = rn_value ^ op2; break;
        case 0x2: result = rn_value - op2; break;
        case 0x3: result = op2 - rn_value; break;
        case 0x4: result = rn_value + op2; break;
        case 0x5: result = rn_value + op2 + c_in; break;
        case 0x6: result = rn_value - op2 - (c_in ^ 1); break;
        case 0x7: result = op2 - rn_value - (c_in ^ 1); break;
        case 0x8:
        case 0x9:
        case 0xA:
        case 0xB: return false; /* MRS/MSR are decoded before */
        case 0xC: result = rn_value | op2; break;
        case 0xD: result = op2; break;
        case 0xE: result = rn_value & ~op2; break;
        default: result = ~op2; break;
    }
    if (rd == 15) {
        pk.r[15] = result & ~3u;
        return true;
    }
    pk.r[rd] = result;
    return false;
}

static bool PKS_FN(arm_multiply)(u32 op) {
    const u32 rd = (op >> 16) & 0xF;
    const u32 rn = (op >> 12) & 0xF;
    const u32 rs = (op >> 8) & 0xF;
    const u32 rm = op & 0xF;
    u32 result = pk.r[rm] * pk.r[rs];
    if (op & 0x00200000)
        result += pk.r[rn];
    pk.r[rd] = result;
    if (op & 0x00100000)
        set_nz(result);
    pk.extra_cycles += 2;
    return rd == 15;
}

static bool PKS_FN(arm_multiply_long)(u32 op) {
    const u32 rdhi = (op >> 16) & 0xF;
    const u32 rdlo = (op >> 12) & 0xF;
    const u32 rs = (op >> 8) & 0xF;
    const u32 rm = op & 0xF;
    u64 result;
    if (op & 0x00400000)
        result = (u64)((s64)(s32)pk.r[rm] * (s32)pk.r[rs]);
    else
        result = (u64)pk.r[rm] * pk.r[rs];
    if (op & 0x00200000)
        result += ((u64)pk.r[rdhi] << 32) | pk.r[rdlo];
    pk.r[rdlo] = (u32)result;
    pk.r[rdhi] = (u32)(result >> 32);
    if (op & 0x00100000) {
        pk.cpsr &= ~(FLAG_N | FLAG_Z);
        if (result >> 63)
            pk.cpsr |= FLAG_N;
        if (result == 0)
            pk.cpsr |= FLAG_Z;
    }
    pk.extra_cycles += 3;
    return rdhi == 15 || rdlo == 15;
}

static bool PKS_FN(arm_swap)(u32 op) {
    const u32 rn = (op >> 16) & 0xF;
    const u32 rd = (op >> 12) & 0xF;
    const u32 rm = op & 0xF;
    const u32 addr = pk.r[rn];
    if (op & 0x00400000) {
        const u32 value = read8(addr);
        write8(addr, pk.r[rm]);
        pk.r[rd] = value;
    } else {
        const u32 value = read_rotated32(addr);
        write32(addr & ~3u, pk.r[rm]);
        pk.r[rd] = value;
    }
    pk.extra_cycles += 3;
    return rd == 15;
}

static bool PKS_FN(arm_halfword_transfer)(u32 op, u32 cur) {
    const bool p = (op & 0x01000000) != 0;
    const bool u = (op & 0x00800000) != 0;
    const bool imm = (op & 0x00400000) != 0;
    const bool w = (op & 0x00200000) != 0;
    const bool l = (op & 0x00100000) != 0;
    const u32 rn = (op >> 16) & 0xF;
    const u32 rd = (op >> 12) & 0xF;
    const u32 sh = (op >> 5) & 3;

    const u32 offset = imm ? (((op >> 4) & 0xF0) | (op & 0xF)) : pk.r[op & 0xF];
    const u32 base = pk.r[rn];
    const u32 offset_addr = u ? base + offset : base - offset;
    const u32 addr = p ? offset_addr : base;
    bool pc = false;

    if (l) {
        u32 value;
        switch (sh) {
            case 1: value = read_rotated16(addr); break;             /* LDRH */
            case 2: value = (u32)(s32)(int8_t)read8(addr); break;   /* LDRSB */
            default: value = read_signed16(addr); break;            /* LDRSH */
        }
        if (!p || w) {
            pk.r[rn] = offset_addr;
            pc = rn == 15;
        }
        pk.r[rd] = value;
        if (rd == 15) {
            pk.r[15] &= ~3u;
            pc = true;
        }
    } else {
        /* STRH (sh == 1). LDRD/STRD don't exist on ARMv4. */
        const u32 value = (rd == 15) ? cur + 12 : pk.r[rd];
        write16(addr & ~1u, value);
        if (!p || w) {
            pk.r[rn] = offset_addr;
            pc = rn == 15;
        }
    }
    pk.extra_cycles += 1;
    return pc;
}

static bool PKS_FN(arm_single_transfer)(u32 op, u32 cur) {
    const bool p = (op & 0x01000000) != 0;
    const bool u = (op & 0x00800000) != 0;
    const bool b = (op & 0x00400000) != 0;
    const bool w = (op & 0x00200000) != 0;
    const bool l = (op & 0x00100000) != 0;
    const u32 rn = (op >> 16) & 0xF;
    const u32 rd = (op >> 12) & 0xF;

    u32 offset;
    if (op & 0x02000000) {
        u32 carry = (pk.cpsr >> 29) & 1;
        offset = shift_imm(pk.r[op & 0xF], (op >> 5) & 3, (op >> 7) & 0x1F, &carry);
    } else {
        offset = op & 0xFFF;
    }

    const u32 base = pk.r[rn];
    const u32 offset_addr = u ? base + offset : base - offset;
    const u32 addr = p ? offset_addr : base;
    bool pc = false;

    if (l) {
        const u32 value = b ? read8(addr) : read_rotated32(addr);
        if (!p || w) {
            pk.r[rn] = offset_addr;
            pc = rn == 15;
        }
        if (rd == 15) {
            pk.r[15] = value & ~3u;
            pc = true;
        } else {
            pk.r[rd] = value;
        }
    } else {
        const u32 value = (rd == 15) ? cur + 12 : pk.r[rd];
        if (b)
            write8(addr, value);
        else
            write32(addr & ~3u, value);
        if (!p || w) {
            pk.r[rn] = offset_addr;
            pc = rn == 15;
        }
    }
    pk.extra_cycles += 1;
    return pc;
}

static bool PKS_FN(arm_block_transfer)(u32 op, u32 cur) {
    const bool p = (op & 0x01000000) != 0;
    const bool u = (op & 0x00800000) != 0;
    const bool s = (op & 0x00400000) != 0;
    const bool w = (op & 0x00200000) != 0;
    const bool l = (op & 0x00100000) != 0;
    const u32 rn = (op >> 16) & 0xF;
    const u32 list = op & 0xFFFF;

    const u32 count = list ? popcount16(list) : 16;
    const u32 base = pk.r[rn];
    u32 addr, new_base;
    if (u) {
        addr = base + (p ? 4 : 0);
        new_base = base + count * 4;
    } else {
        addr = base - count * 4 + (p ? 0 : 4);
        new_base = base - count * 4;
    }

    /* S bit without PC in an LDM, or in any STM: transfer the user mode registers. */
    const bool user_bank = s && !(l && (list & 0x8000));
    const u32 saved_mode = pk.cpsr & 0x1F;
    const bool switched = user_bank && bank_of(saved_mode) != BANK_USR;
    if (switched)
        switch_mode(MODE_USR);

    if (l) {
        for (u32 i = 0, m = list; m; i++, m >>= 1) {
            if (m & 1) {
                pk.r[i] = read32(addr & ~3u);
                addr += 4;
            }
        }
    } else {
        bool first = true;
        for (u32 i = 0, m = list; m; i++, m >>= 1) {
            if (!(m & 1))
                continue;
            u32 value;
            if (i == 15)
                value = cur + 12;
            else if (i == rn && !first)
                value = new_base;
            else
                value = pk.r[i];
            write32(addr & ~3u, value);
            first = false;
            addr += 4;
        }
    }

    if (switched)
        switch_mode(saved_mode);

    if (w && !(l && (list & (1u << rn))))
        pk.r[rn] = new_base;

    pk.extra_cycles += count;
    if (l && (list & 0x8000)) {
        if (s && has_spsr())
            set_cpsr(pk.spsr[bank_of(pk.cpsr)]);
        pk.r[15] &= (pk.cpsr & FLAG_T) ? ~1u : ~3u;
        return true;
    }
    return w && rn == 15;
}

static void PKS_FN(arm_mrs)(u32 op) {
    const u32 rd = (op >> 12) & 0xF;
    if ((op & 0x00400000) && has_spsr())
        pk.r[rd] = pk.spsr[bank_of(pk.cpsr)];
    else
        pk.r[rd] = pk.cpsr;
}

static void PKS_FN(arm_msr)(u32 op) {
    u32 value;
    if (op & 0x02000000)
        value = rotr(op & 0xFF, ((op >> 8) & 0xF) * 2);
    else
        value = pk.r[op & 0xF];

    u32 mask = 0;
    if (op & 0x00080000)
        mask |= 0xFF000000u;
    if (op & 0x00010000)
        mask |= 0x000000FFu;

    if (op & 0x00400000) {
        if (has_spsr()) {
            u32 *spsr = &pk.spsr[bank_of(pk.cpsr)];
            *spsr = (*spsr & ~mask) | (value & mask);
        }
    } else {
        if ((pk.cpsr & 0x1F) == MODE_USR)
            mask &= 0xFF000000u;
        set_cpsr((pk.cpsr & ~mask) | (value & mask));
    }
}

static void PKS_FN(execute_arm)(u32 op, u32 cur) {
    const u32 next = cur + 4;
    pk.r[15] = cur + 8;
    bool pc;

    switch ((op >> 25) & 7) {
        case 0:
            if ((op & 0x90) == 0x90) {
                if ((op & 0x60) == 0) {
                    if ((op & 0x0FC000F0) == 0x00000090)
                        pc = arm_multiply(op);
                    else if ((op & 0x0F8000F0) == 0x00800090)
                        pc = arm_multiply_long(op);
                    else if ((op & 0x0FB00FF0) == 0x01000090)
                        pc = arm_swap(op);
                    else
                        goto undefined;
                } else {
                    pc = arm_halfword_transfer(op, cur);
                }
                break;
            }
            if ((op & 0x01900000) == 0x01000000) {
                /* TST/TEQ/CMP/CMN without S: BX, MRS, MSR */
                if ((op & 0x0FFFFFF0) == 0x012FFF10) {
                    branch_exchange(pk.r[op & 0xF]);
                    return;
                }
                if ((op & 0x0FBF0FFF) == 0x010F0000) {
                    arm_mrs(op);
                    pk.r[15] = next;
                    return;
                }
                if ((op & 0x0DB0F000) == 0x0120F000) {
                    arm_msr(op);
                    pk.r[15] = next;
                    return;
                }
                goto undefined;
            }
            pc = arm_data_processing(op, cur);
            break;
        case 1:
            if ((op & 0x01900000) == 0x01000000) {
                if ((op & 0x0DB0F000) == 0x0120F000) {
                    arm_msr(op);
                    pk.r[15] = next;
                    return;
                }
                goto undefined;
            }
            pc = arm_data_processing(op, cur);
            break;
        case 2:
            pc = arm_single_transfer(op, cur);
            break;
        case 3:
            if (op & 0x10)
                goto undefined;
            pc = arm_single_transfer(op, cur);
            break;
        case 4:
            pc = arm_block_transfer(op, cur);
            break;
        case 5: { /* B, BL */
            const s32 offset = (s32)(op << 8) >> 6;
            if (op & 0x01000000)
                pk.r[14] = next;
            const u32 target = cur + 8 + (u32)offset;
            if (target == cur && !(op & 0x01000000) && !(pk.cpsr & FLAG_I))
                pk.idle = true;
            pk.r[15] = target;
            return;
        }
        case 7:
            if ((op & 0x0F000000) == 0x0F000000) { /* SWI */
                exception(0x08, MODE_SVC, next, false);
                return;
            }
            goto undefined;
        default:
            goto undefined;
    }
    if (!pc)
        pk.r[15] = next;
    return;

undefined:
    /* Undefined instruction or coprocessor access. */
    exception(0x04, MODE_UND, next, false);
}

/* ------------------------------------------------------------------- Thumb */

/* A short Thumb loop that only loads from memory and compares, like
 * "while (*flag != 0);", can only end when an interrupt handler changes the
 * memory: time is skipped until then. Called at a taken backward branch at
 * cur to target. The loop must not have read I/O registers. */
static bool thumb_loop_waits(u32 target, u32 cur) {
    for (u32 a = target; a < cur; a += 2) {
        const u32 op = fetch16(a);
        if ((op & 0xF800) == 0x2000 ||   /* MOV Rd, #imm */
            (op & 0xF800) == 0x2800 ||   /* CMP Rd, #imm */
            (op & 0xFFC0) == 0x4280 ||   /* CMP Rd, Rs */
            (op & 0xFFC0) == 0x4200 ||   /* TST Rd, Rs */
            (op & 0xF800) == 0x5800 ||   /* LDR/LDRH/LDRB/LDRSH Rd, [Rb, Ro] */
            (op & 0xFE00) == 0x5600 ||   /* LDRSB Rd, [Rb, Ro] */
            (op & 0xF800) == 0x6800 ||   /* LDR Rd, [Rb, #imm] */
            (op & 0xF800) == 0x7800 ||   /* LDRB Rd, [Rb, #imm] */
            (op & 0xF800) == 0x8800 ||   /* LDRH Rd, [Rb, #imm] */
            (op & 0xF800) == 0x4800)     /* LDR Rd, [PC, #imm] */
            continue;
        return false;
    }
    return true;
}

static void PKS_FN(loop_check)(u32 target, u32 cur) {
    const bool io = pk.io_touched;
    pk.io_touched = false;
    if (io || (pk.cpsr & FLAG_I) || cur - target > 8)
        return;
    if (target == pk.idle_loop_pc) {
        pk.idle = true;
        return;
    }
    if (target == pk.busy_loop_pc)
        return;
    const bool waits = thumb_loop_waits(target, cur);
    /* Code in RAM may change, it is checked each time */
    if (!((target >> 24) == 0 && (pk.f_ctrl & 1))) {
        if (waits)
            pk.idle_loop_pc = target;
        else
            pk.busy_loop_pc = target;
    }
    pk.idle = waits;
}

static void PKS_FN(execute_thumb)(u32 op, u32 cur) {
    /* r[15] is already the next instruction (cur + 2); the visible PC is cur + 4. */
    const u32 pc = cur + 4;
    u32 *const r = pk.r;

    switch (op >> 13) {
        case 0:
            if ((op & 0x1800) == 0x1800) { /* add/subtract */
                const u32 rd = op & 7;
                const u32 rs = (op >> 3) & 7;
                const u32 operand = (op & 0x0400) ? ((op >> 6) & 7) : r[(op >> 6) & 7];
                if (op & 0x0200)
                    r[rd] = alu_sub_flags(r[rs], operand, 1);
                else
                    r[rd] = alu_add_flags(r[rs], operand, 0);
            } else { /* move shifted register */
                const u32 rd = op & 7;
                const u32 rs = (op >> 3) & 7;
                u32 carry = (pk.cpsr >> 29) & 1;
                const u32 amount = (op >> 6) & 0x1F;
                const u32 type = (op >> 11) & 3;
                const u32 result = (type == 0 && amount == 0) ? r[rs] : shift_imm(r[rs], type, amount, &carry);
                r[rd] = result;
                set_nzc(result, carry);
            }
            return;
        case 1: { /* mov/cmp/add/sub immediate */
            const u32 rd = (op >> 8) & 7;
            const u32 imm = op & 0xFF;
            switch ((op >> 11) & 3) {
                case 0: r[rd] = imm; set_nz(imm); break;
                case 1: alu_sub_flags(r[rd], imm, 1); break;
                case 2: r[rd] = alu_add_flags(r[rd], imm, 0); break;
                default: r[rd] = alu_sub_flags(r[rd], imm, 1); break;
            }
            return;
        }
        case 2: {
            if ((op & 0xFC00) == 0x4000) { /* ALU operations */
                const u32 rd = op & 7;
                const u32 rs_value = r[(op >> 3) & 7];
                const u32 rd_value = r[rd];
                const u32 c_in = (pk.cpsr >> 29) & 1;
                u32 carry = c_in;
                u32 result;
                switch ((op >> 6) & 0xF) {
                    case 0x0: result = rd_value & rs_value; set_nz(result); r[rd] = result; break; /* AND */
                    case 0x1: result = rd_value ^ rs_value; set_nz(result); r[rd] = result; break; /* EOR */
                    case 0x2: /* LSL */
                    case 0x3: /* LSR */
                    case 0x4: /* ASR */
                    case 0x7: { /* ROR */
                        static const u8 types[8] = {0, 0, 0, 1, 2, 0, 0, 3};
                        result = shift_reg(rd_value, types[(op >> 6) & 0xF], rs_value, &carry);
                        set_nzc(result, carry);
                        r[rd] = result;
                        pk.extra_cycles++;
                        break;
                    }
                    case 0x5: r[rd] = alu_add_flags(rd_value, rs_value, c_in); break;           /* ADC */
                    case 0x6: r[rd] = alu_sub_flags(rd_value, rs_value, c_in); break;           /* SBC */
                    case 0x8: set_nz(rd_value & rs_value); break;                               /* TST */
                    case 0x9: r[rd] = alu_sub_flags(0, rs_value, 1); break;                     /* NEG */
                    case 0xA: alu_sub_flags(rd_value, rs_value, 1); break;                      /* CMP */
                    case 0xB: alu_add_flags(rd_value, rs_value, 0); break;                      /* CMN */
                    case 0xC: result = rd_value | rs_value; set_nz(result); r[rd] = result; break; /* ORR */
                    case 0xD: /* MUL */
                        result = rd_value * rs_value;
                        set_nz(result);
                        r[rd] = result;
                        pk.extra_cycles += 2;
                        break;
                    case 0xE: result = rd_value & ~rs_value; set_nz(result); r[rd] = result; break; /* BIC */
                    default: result = ~rs_value; set_nz(result); r[rd] = result; break;            /* MVN */
                }
                return;
            }
            if ((op & 0xFC00) == 0x4400) { /* hi register operations, BX */
                const u32 rd = (op & 7) | ((op >> 4) & 8);
                const u32 rs = (op >> 3) & 0xF;
                const u32 rs_value = (rs == 15) ? pc : r[rs];
                switch ((op >> 8) & 3) {
                    case 0: { /* ADD */
                        const u32 result = ((rd == 15) ? pc : r[rd]) + rs_value;
                        if (rd == 15)
                            r[15] = result & ~1u;
                        else
                            r[rd] = result;
                        break;
                    }
                    case 1: /* CMP */
                        alu_sub_flags((rd == 15) ? pc : r[rd], rs_value, 1);
                        break;
                    case 2: /* MOV */
                        if (rd == 15)
                            r[15] = rs_value & ~1u;
                        else
                            r[rd] = rs_value;
                        break;
                    default: /* BX */
                        branch_exchange(rs_value);
                        break;
                }
                return;
            }
            if ((op & 0xF800) == 0x4800) { /* LDR pc-relative */
                r[(op >> 8) & 7] = read32((pc & ~2u) + ((op & 0xFF) << 2));
                pk.extra_cycles++;
                return;
            }
            /* load/store with register offset */
            const u32 rd = op & 7;
            const u32 addr = r[(op >> 3) & 7] + r[(op >> 6) & 7];
            if (op & 0x0200) { /* sign-extended byte/halfword */
                switch ((op >> 10) & 3) {
                    case 0: write16(addr & ~1u, r[rd]); break;                     /* STRH */
                    case 1: r[rd] = (u32)(s32)(int8_t)read8(addr); break;          /* LDSB */
                    case 2: r[rd] = read_rotated16(addr); break;                   /* LDRH */
                    default: r[rd] = read_signed16(addr); break;                   /* LDSH */
                }
            } else {
                switch ((op >> 10) & 3) {
                    case 0: write32(addr & ~3u, r[rd]); break;  /* STR */
                    case 1: write8(addr, r[rd]); break;         /* STRB */
                    case 2: r[rd] = read_rotated32(addr); break; /* LDR */
                    default: r[rd] = read8(addr); break;        /* LDRB */
                }
            }
            pk.extra_cycles++;
            return;
        }
        case 3: { /* load/store with immediate offset */
            const u32 rd = op & 7;
            const u32 base = r[(op >> 3) & 7];
            const u32 imm = (op >> 6) & 0x1F;
            if (op & 0x1000) { /* byte */
                const u32 addr = base + imm;
                if (op & 0x0800)
                    r[rd] = read8(addr);
                else
                    write8(addr, r[rd]);
            } else {
                const u32 addr = base + imm * 4;
                if (op & 0x0800)
                    r[rd] = read_rotated32(addr);
                else
                    write32(addr & ~3u, r[rd]);
            }
            pk.extra_cycles++;
            return;
        }
        case 4:
            if (!(op & 0x1000)) { /* load/store halfword */
                const u32 rd = op & 7;
                const u32 addr = r[(op >> 3) & 7] + ((op >> 6) & 0x1F) * 2;
                if (op & 0x0800)
                    r[rd] = read_rotated16(addr);
                else
                    write16(addr & ~1u, r[rd]);
            } else { /* SP-relative load/store */
                const u32 rd = (op >> 8) & 7;
                const u32 addr = r[13] + (op & 0xFF) * 4;
                if (op & 0x0800)
                    r[rd] = read_rotated32(addr);
                else
                    write32(addr & ~3u, r[rd]);
            }
            pk.extra_cycles++;
            return;
        case 5:
            if (!(op & 0x1000)) { /* load address */
                const u32 rd = (op >> 8) & 7;
                const u32 imm = (op & 0xFF) * 4;
                r[rd] = (op & 0x0800) ? r[13] + imm : (pc & ~2u) + imm;
                return;
            }
            if ((op & 0xFF00) == 0xB000) { /* add offset to SP */
                const u32 imm = (op & 0x7F) * 4;
                r[13] = (op & 0x80) ? r[13] - imm : r[13] + imm;
                return;
            }
            if ((op & 0xF600) == 0xB400) { /* push/pop */
                const u32 list = op & 0xFF;
                const bool extra = (op & 0x0100) != 0;
                const u32 count = popcount16(list) + (extra ? 1 : 0);
                if (op & 0x0800) { /* POP */
                    u32 addr = r[13];
                    for (u32 i = 0, m = list; m; i++, m >>= 1) {
                        if (m & 1) {
                            r[i] = read32(addr);
                            addr += 4;
                        }
                    }
                    if (extra) {
                        /* ARMv4T: no interworking on POP {pc}. */
                        r[15] = read32(addr) & ~1u;
                        addr += 4;
                    }
                    r[13] = addr;
                } else { /* PUSH */
                    u32 addr = r[13] - count * 4;
                    r[13] = addr;
                    for (u32 i = 0, m = list; m; i++, m >>= 1) {
                        if (m & 1) {
                            write32(addr, r[i]);
                            addr += 4;
                        }
                    }
                    if (extra)
                        write32(addr, r[14]);
                }
                pk.extra_cycles += count;
                return;
            }
            break; /* undefined */
        case 6: {
            if (!(op & 0x1000)) { /* multiple load/store */
                const u32 rb = (op >> 8) & 7;
                const u32 list = op & 0xFF;
                u32 addr = r[rb];
                const u32 count = popcount16(list);
                const u32 new_base = addr + count * 4;
                bool first = true;
                for (u32 i = 0, m = list; m; i++, m >>= 1) {
                    if (!(m & 1))
                        continue;
                    if (op & 0x0800)
                        r[i] = read32(addr & ~3u);
                    else
                        write32(addr & ~3u, (i == rb && !first) ? new_base : r[i]);
                    first = false;
                    addr += 4;
                }
                if (!((op & 0x0800) && (list & (1u << rb))))
                    r[rb] = new_base;
                pk.extra_cycles += count;
                return;
            }
            const u32 cond = (op >> 8) & 0xF;
            if (cond == 0xF) { /* SWI */
                exception(0x08, MODE_SVC, cur + 2, false);
                return;
            }
            if (cond == 0xE)
                break; /* undefined */
            if (check_cond(cond)) {
                const u32 target = pc + (u32)((s32)(int8_t)(op & 0xFF) * 2);
                if (target < cur)
                    loop_check(target, cur);
                r[15] = target;
            }
            return;
        }
        default: /* 7 */
            switch ((op >> 11) & 3) {
                case 0: { /* B */
                    const s32 offset = (s32)(op << 21) >> 20;
                    const u32 target = pc + (u32)offset;
                    if (target == cur && !(pk.cpsr & FLAG_I))
                        pk.idle = true;
                    r[15] = target;
                    return;
                }
                case 2: /* BL, first half */
                    r[14] = pc + (u32)((s32)(op << 21) >> 9);
                    return;
                case 3: { /* BL, second half */
                    const u32 target = r[14] + ((op & 0x7FF) << 1);
                    r[14] = (cur + 2) | 1;
                    r[15] = target & ~1u;
                    return;
                }
                default:
                    break; /* BLX is ARMv5 */
            }
            break;
    }

    exception(0x04, MODE_UND, cur + 2, false);
}

/* Runs up to n instructions, stops at an idle loop or an event. */
static u32 PKS_FN(cpu_run)(u32 n, u32 stop_events) {
    u32 done = 0;
    pk.extra_cycles = 0;
    while (done < n) {
        if (UNLIKELY(pk.int_pending)) {
            pk.idle = false;
            if (pk.fiq_line && !(pk.cpsr & FLAG_F))
                exception(0x1C, MODE_FIQ, pk.r[15] + 4, true);
            else
                exception(0x18, MODE_IRQ, pk.r[15] + 4, false);
        } else if (UNLIKELY(pk.idle)) {
            break;
        }

        const u32 cur = pk.r[15];
#ifdef PKS_PROFILE
        { extern void pks_prof(u32, u32); pks_prof(cur, pk.cpsr & FLAG_T); }
#endif
        if (pk.cpsr & FLAG_T) {
            pk.r[15] = cur + 2;
            execute_thumb(fetch16(cur), cur);
        } else {
            const u32 op = fetch32(cur);
            if ((op >> 28) == 0xE || check_cond(op >> 28)) {
                execute_arm(op, cur);
            } else {
                pk.r[15] = cur + 4;
            }
        }
        done++;
        if (UNLIKELY(pk.events & stop_events))
            break;
    }
    pk.instructions += done;
    return done + pk.extra_cycles;
}

/* ------------------------------------------------------------- peripherals */

static void set_clock_hz(void) {
    const u32 mode = pk.clk_mode & 0x0F;
    if (mode == 0)
        pk.clock_hz = 32768;
    else if (mode <= 5)
        pk.clock_hz = (31u * 0x8000u) >> (5 - mode);
    else if (mode == 6)
        pk.clock_hz = 61u * 0x8000u;
    else if (mode == 7)
        pk.clock_hz = 61u * 0x10000u;
    else
        pk.clock_hz = 61u * 0x20000u;
}

static void tick_second(void) {
#define INC(bcd, wrap_at, reset_to)                                                                                    \
    ({                                                                                                                 \
        int v_ = from_bcd(bcd) + 1;                                                                                    \
        const bool carry_ = v_ >= (wrap_at);                                                                           \
        if (carry_)                                                                                                    \
            v_ = (reset_to);                                                                                           \
        (bcd) = to_bcd(v_);                                                                                            \
        carry_;                                                                                                        \
    })
    if (!INC(pk.rtc_sec, 60, 0) || !INC(pk.rtc_min, 60, 0) || !INC(pk.rtc_hour, 24, 0))
        return;

    pk.rtc_dow = (pk.rtc_dow >= 7) ? 1 : (pk.rtc_dow + 1);
    static const u8 month_days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    int month = from_bcd(pk.rtc_month);
    if (month < 1)
        month = 1;
    if (month > 12)
        month = 12;
    const int year = from_bcd(pk.rtc_year);
    const int days = month_days[month - 1] + ((month == 2 && (year % 4) == 0) ? 1 : 0);
    if (!INC(pk.rtc_day, days + 1, 1) || !INC(pk.rtc_month, 13, 1))
        return;
    INC(pk.rtc_year, 100, 0);
#undef INC
}

static void increment_rtc_field(u32 field) {
#define INC(bcd, wrap_at, reset_to)                                                                                    \
    do {                                                                                                               \
        const int v_ = from_bcd(bcd) + 1;                                                                              \
        (bcd) = to_bcd((v_ >= (wrap_at)) ? (reset_to) : v_);                                                           \
    } while (0)
    switch (field) {
        case 0: INC(pk.rtc_sec, 60, 0); break;
        case 1: INC(pk.rtc_min, 60, 0); break;
        case 2: INC(pk.rtc_hour, 24, 0); break;
        case 3: pk.rtc_dow = (pk.rtc_dow >= 7) ? 1 : (pk.rtc_dow + 1); break;
        case 4: INC(pk.rtc_day, 32, 1); break;
        case 5: INC(pk.rtc_month, 13, 1); break;
        case 6: INC(pk.rtc_year, 100, 0); break;
        default: break;
    }
#undef INC
}

static void advance_rtc(u32 ticks) {
    if (ticks == 0)
        return;
    if (pk.rtc_mode & 1) {
        /* Paused: the interrupt runs at 4096 Hz, the time doesn't change. */
        const u32 edges = ((pk.rtc_sub & 7) + ticks) / 8;
        pk.rtc_sub = (pk.rtc_sub + ticks) & 0x7FFF;
        if (edges)
            pk.int_latch |= INT_RTC;
        return;
    }
    pk.rtc_sub += ticks;
    while (pk.rtc_sub >= 32768) {
        pk.rtc_sub -= 32768;
        tick_second();
        pk.int_latch |= INT_RTC;
    }
}

/* cycles < 2^17 (pks_run never passes more) */
static void PKS_FN(advance_rtc_cycles)(u32 cycles) {
    const u32 hz = pk.clock_hz;
    pk.rtc_frac += cycles << 15;
    if (pk.rtc_frac < hz)
        return;
    u32 ticks = 0;
    if (pk.rtc_frac >= 4 * hz) {
        ticks = pk.rtc_frac / hz; /* hardware divider */
        pk.rtc_frac -= ticks * hz;
    }
    while (pk.rtc_frac >= hz) {
        pk.rtc_frac -= hz;
        ticks++;
    }
    advance_rtc(ticks);
}

static void PKS_FN(advance)(u32 cycles) {
    static const u8 div_shift[4] = {1, 5, 9, 1}; /* 2, 32, 512, 2 */
    for (u32 i = 0; i < 3; i++) {
        pks_timer_t *t = &pk.timers[i];
        if (!(t->mode & 4))
            continue;
        t->prescale += cycles;
        const u32 shift = div_shift[t->mode & 3];
        u32 ticks = t->prescale >> shift;
        if (ticks == 0)
            continue;
        t->prescale &= (1u << shift) - 1;
        if (ticks <= t->count) {
            t->count -= ticks;
            continue;
        }
        ticks -= t->count + 1;
        t->count = t->reload - (ticks % (t->reload + 1));
        pk.int_latch |= (i == 2) ? (1u << 13) : (1u << (7 + i));
    }

    if (pk.clk_ready_delay > 0)
        pk.clk_ready_delay = (pk.clk_ready_delay > cycles) ? (pk.clk_ready_delay - cycles) : 0;

    advance_rtc_cycles(cycles);
    update_interrupts();
}

static void raise_interrupt(u32 bits) {
    pk.int_latch |= bits;
    update_interrupts();
}

static u32 get_int_input(void) {
    const bool rtc_level = (pk.rtc_mode & 1) ? ((pk.rtc_sub & 7) < 4) : (pk.rtc_sub < 16384);
    return pk.buttons | (pk.com_irq_level ? INT_COM : 0) | (rtc_level ? INT_RTC : 0) | (pk.docked ? INT_DOCK : 0);
}

static inline u32 get_int_latch(void) {
    /* The buttons are level triggered and not latched. */
    return (pk.int_latch | pk.buttons) & pk.int_mask;
}

static void PKS_FN(update_interrupts)(void) {
    const u32 latch = get_int_latch();
    pk.irq_line = (latch & ~INT_FIQ_MASK) != 0;
    pk.fiq_line = (latch & INT_FIQ_MASK) != 0;
    update_int_pending();
    if (pk.halted && (latch & INT_WAKEUP))
        pk.halted = false;
}

static void update_com_interrupt(void) {
    const bool level = (pk.com_stat2 & pk.com_ctrl1 & 3) != 0;
    if (level && !pk.com_irq_level)
        pk.int_latch |= INT_COM;
    pk.com_irq_level = level;
    update_interrupts();
}

#ifdef PKS_TRACE
#include <stdio.h>
static int trace_on;
void pks_trace(int on) { trace_on = on; }
#define TRACE(...) do { if (trace_on) printf(__VA_ARGS__); } while (0)
#else
void pks_trace(int on) { (void)on; }
#define TRACE(...) do { } while (0)
#endif

static u32 io_read_(u32 addr);
static void apply_select(void);
static void com_polled(void);
static void check_pending_select(void);
static u32 PKS_FN(io_read)(u32 addr) {
    pk.io_touched = true;
    const u32 v = io_read_(addr);
    if ((addr >> 20) == 0x0C0 || (addr >> 20) == 0x0A0)
        TRACE("  [%08X] R %08X -> %X pc=%08X\n", (unsigned)pk.instructions, (unsigned)addr, (unsigned)v, (unsigned)pk.r[15]);
    return v;
}

static u32 PKS_FN(io_read_)(u32 addr) {
    switch (addr >> 20) {
        case 0x060: /* memory control */
            if (addr >= 0x06000300 && addr < 0x06000400)
                return load32(&pk.extra_flash[addr & 0xFC]);
            if (addr >= 0x06000100 && addr < 0x06000140)
                return pk.f_bank_val[(addr >> 2) & 15];
            switch (addr) {
                case 0x06000000: return pk.f_ctrl;
                case 0x06000004: return 0;
                case 0x06000008: return pk.f_bank_flg;
                case 0x0600000C:
                case 0x06000010: return pk.f_wait2 | 4; /* a write finishes at once */
                default: return 0;
            }

        case 0x0A0: case 0x0A1: case 0x0A2: case 0x0A3:
        case 0x0A4: case 0x0A5: case 0x0A6: case 0x0A7: /* interrupts */
            if (addr == 0x0A000000)
                return get_int_latch();
            if (addr == 0x0A000004)
                return get_int_input();
            return pk.int_mask;

        case 0x0A8: case 0x0A9: case 0x0AA: case 0x0AB:
        case 0x0AC: case 0x0AD: case 0x0AE: case 0x0AF: { /* timers */
            const u32 index = (addr >> 4) & 0xF;
            if (index > 2 || (addr & 0xC) == 0xC)
                return pk.timers[0].reload;
            const pks_timer_t *t = &pk.timers[index];
            return ((addr & 0xC) == 0) ? t->reload : ((addr & 0xC) == 4) ? t->count : t->mode;
        }

        case 0x0B0: case 0x0B1: case 0x0B2: case 0x0B3:
        case 0x0B4: case 0x0B5: case 0x0B6: case 0x0B7: /* clock */
            return pk.clk_mode | ((pk.clk_ready_delay == 0) ? 0x10 : 0);

        case 0x0B8: case 0x0B9: case 0x0BA: case 0x0BB:
        case 0x0BC: case 0x0BD: case 0x0BE: case 0x0BF: /* RTC */
            if (addr == 0x0B800000)
                return pk.rtc_mode;
            if (addr == 0x0B80000C)
                return pk.rtc_day | ((u32)pk.rtc_month << 8) | ((u32)pk.rtc_year << 16);
            return pk.rtc_sec | ((u32)pk.rtc_min << 8) | ((u32)pk.rtc_hour << 16) | ((u32)pk.rtc_dow << 24);

        case 0x0C0: /* serial port */
            switch (addr) {
                case 0x0C000000: return pk.com_mode;
                case 0x0C000004: {
                    const u32 v = pk.com_stat1;
                    com_polled();
                    return v;
                }
                case 0x0C000008: return pk.com_rx;
                case 0x0C000010: return pk.com_ctrl1;
                case 0x0C000014: {
                    const u32 v = pk.com_stat2 & pk.com_ctrl1 & 3;
                    com_polled();
                    return v;
                }
                default: return pk.selected ? 2 : 0;
            }

        case 0x0C8: /* infrared */
            return (addr & 4) ? pk.irda_data : pk.irda_mode;

        case 0x0D0: /* LCD */
            if (addr >= 0x0D000100 && addr < 0x0D000180)
                return pk.vram[(addr >> 2) & 31];
            if (addr == 0x0D000000)
                return pk.lcd_mode;
            if (addr == 0x0D000004)
                return pk.lcd_cal;
            return 0;

        case 0x0D8: /* ports, sound, battery */
            switch (addr) {
                case 0x0D800000: return pk.iop_ctrl;
                case 0x0D80000C: return (pk.iop_data & 0x0F) | (pk.docked ? 0x10 : 0);
                case 0x0D800010: return pk.dac_ctrl;
                case 0x0D800014: return pk.dac_data;
                case 0x0D800020: return pk.batt_ctrl;
                default: return 0;
            }

        default:
            return 0;
    }
}

static void PKS_FN(io_write)(u32 addr, u32 value) {
    if ((addr >> 20) == 0x0C0 || (addr >> 20) == 0x0A0)
        TRACE("  [%08X] W %08X <- %X pc=%08X\n", (unsigned)pk.instructions, (unsigned)addr, (unsigned)value, (unsigned)pk.r[15]);
    switch (addr >> 20) {
        case 0x060:
            if (addr >= 0x06000100 && addr < 0x06000140) {
                pk.f_bank_val[(addr >> 2) & 15] = value & 0xF;
                update_virtual_map();
                return;
            }
            switch (addr) {
                case 0x06000000:
                    /* Bit 0 (RAM at address 0) can't be cleared again. */
                    pk.f_ctrl = (pk.f_ctrl & 1) | (value & 3);
                    update_virtual_map();
                    break;
                case 0x06000008:
                    pk.f_bank_flg = value & 0xFFFF;
                    update_virtual_map();
                    break;
                case 0x0600000C:
                    pk.f_wait1 = value;
                    break;
                case 0x06000010:
                    pk.f_wait2 = value & 0x7B;
                    if (!(value & 1)) {
                        pk.flash_unlock = 0;
                        pk.flash_sector = -1;
                    }
                    break;
                default:
                    break;
            }
            return;

        case 0x0A0:
            if (addr == 0x0A000008)
                pk.int_mask |= value & 0x3FFF;
            else if (addr == 0x0A00000C)
                pk.int_mask &= ~value;
            else if (addr == 0x0A000010)
                pk.int_latch &= ~value;
            update_interrupts();
            return;

        case 0x0A8: {
            const u32 index = (addr >> 4) & 0xF;
            if (index > 2)
                return;
            pks_timer_t *t = &pk.timers[index];
            if ((addr & 0xC) == 0) {
                /* Only while the timer is stopped, then it sets the count too. */
                if (!(t->mode & 4)) {
                    t->reload = value & 0xFFFF;
                    t->count = t->reload;
                }
            } else if ((addr & 0xC) == 8) {
                if ((value & 4) && !(t->mode & 4))
                    t->prescale = 0;
                t->mode = value & 7;
            }
            return;
        }

        case 0x0B0:
            if (addr == 0x0B000000) {
                if ((value & 0xF) != (pk.clk_mode & 0xF)) {
                    pk.clk_mode = value & 0xF;
                    set_clock_hz();
                    pk.rtc_frac = 0;
                    pk.clk_ready_delay = 64; /* some programs wait for the ready bit to go from 0 to 1 */
                }
            } else if (addr == 0x0B000004 && (value & 1)) {
                pk.halted = true;
                update_interrupts(); /* a pending wakeup interrupt ends it at once */
            }
            return;

        case 0x0B8:
            if (addr == 0x0B800000) {
                pk.rtc_mode = value & 0xF;
                pk.rtc_adjust_writes = 0;
            } else if (addr == 0x0B800004 && (value & 1)) {
                /* Two writes of 1 increment the selected value once. */
                if ((++pk.rtc_adjust_writes & 1) == 0)
                    increment_rtc_field((pk.rtc_mode >> 1) & 7);
            }
            return;

        case 0x0C0:
            switch (addr) {
                case 0x0C000000:
                    pk.com_mode = value & 7;
                    if ((value & 2) && pk.selected) {
                        /* /ACK to the console: the byte was taken, the next one can come.
                         * Not outside a selection (clean-up after a command,
                         * maybe while the next one is held back). */
                        pk.ack_tx = (value & 1) ? pk.com_tx : -1;
                        pk.events |= PKS_EVENT_ACK;
                        pk.com_stat1 &= ~1u;
                        /* It clears the ready flag after the /ACK: the next
                         * byte only counts once it polls again. */
                        pk.polled = false;
                    }
                    break;
                case 0x0C000008:
                    pk.com_tx = (u8)value;
                    break;
                case 0x0C000010:
                    pk.com_ctrl1 = value & 3;
                    update_com_interrupt();
                    break;
                case 0x0C000018:
                    pk.com_stat2 &= ~value;
                    update_com_interrupt();
                    break;
                default:
                    break;
            }
            return;

        case 0x0C8:
            if (addr & 4)
                pk.irda_data = value & 1;
            else
                pk.irda_mode = value & 0xF;
            return;

        case 0x0D0:
            if (addr >= 0x0D000100 && addr < 0x0D000180) {
                write_vram(addr, value, 0xFFFFFFFFu);
            } else if (addr == 0x0D000000) {
                pk.lcd_mode = value & 0xFF;
                pk.screen_version++;
            } else if (addr == 0x0D000004) {
                pk.lcd_cal = value & 0x3F;
            }
            return;

        case 0x0D8:
            switch (addr) {
                case 0x0D800000: pk.iop_ctrl = value & 0xF; break;
                case 0x0D800004: pk.iop_data |= value & 0x6F; pk.screen_version++; break;
                case 0x0D800008: pk.iop_data &= ~value; pk.screen_version++; break;
                case 0x0D800010: pk.dac_ctrl = value & 1; break;
                case 0x0D800014: pk.dac_data = value; break;
                case 0x0D800020: pk.batt_ctrl = value & 7; break;
                default: break;
            }
            return;

        default:
            return;
    }
}

/* --------------------------------------------------------------- interface */

void pks_init(const uint8_t *bios) {
    pk.bios = bios;
    for (u32 cond = 0; cond < 16; cond++) {
        u16 mask = 0;
        for (u32 f = 0; f < 16; f++) {
            const bool n = f & 8, z = f & 4, c = f & 2, v = f & 1;
            bool pass;
            switch (cond) {
                case 0x0: pass = z; break;
                case 0x1: pass = !z; break;
                case 0x2: pass = c; break;
                case 0x3: pass = !c; break;
                case 0x4: pass = n; break;
                case 0x5: pass = !n; break;
                case 0x6: pass = v; break;
                case 0x7: pass = !v; break;
                case 0x8: pass = c && !z; break;
                case 0x9: pass = !c || z; break;
                case 0xA: pass = n == v; break;
                case 0xB: pass = n != v; break;
                case 0xC: pass = !z && (n == v); break;
                case 0xD: pass = z || (n != v); break;
                case 0xE: pass = true; break;
                default: pass = false; break;
            }
            if (pass)
                mask |= (u16)(1u << f);
        }
        cond_lut[cond] = mask;
    }
    memset(pk.bank, 0, sizeof(pk.bank));
    pks_power_on();
}

void pks_power_on(void) {
    const u8 *bios = pk.bios;
    u8 *banks[PKS_NUM_BANKS];
    memcpy(banks, pk.bank, sizeof(banks));
    const bool docked = pk.docked;
    const u8 buttons = pk.buttons;
    memset(&pk, 0, sizeof(pk));
    pk.bios = bios;
    memcpy(pk.bank, banks, sizeof(banks));
    pk.docked = docked;
    pk.buttons = buttons;
    pk.deselect_uptime = 0x80000000u;
    pk.rx_queued = -1;

    /* Extra flash: serial number, LCD calibration (values of psx-spx's unit).
     * MGS Integral checks that the serial number doesn't change, so it is the
     * same for every card. */
    memset(pk.extra_flash, 0xFF, sizeof(pk.extra_flash));
    static const u16 extra[] = {0x6BE7, 0x426C, 0x05CA, 0xFFFF, 0x001A, 0xFFFF, 0x0010, 0xFFFF};
    for (u32 i = 0; i < sizeof(extra) / sizeof(extra[0]); i++) {
        pk.extra_flash[i * 2] = (u8)extra[i];
        pk.extra_flash[i * 2 + 1] = (u8)(extra[i] >> 8);
    }

    pk.f_wait2 = 0x14;
    pk.flash_sector = -1;
    update_virtual_map();

    for (u32 i = 0; i < 3; i++)
        pk.timers[i] = (pks_timer_t){.reload = 0xFFFF, .count = 0xFFFF};
    pk.clk_mode = 7;
    set_clock_hz();

    /* The kernel sets 1999-01-01 at a cold start. */
    pk.rtc_dow = 1;
    pk.rtc_day = 1;
    pk.rtc_month = 1;

    pk.com_stat1 = 2;
    pk.ack_tx = -1;
    pk.iop_data = 0x22; /* bit 1 LED (1 = off), bit 5 speaker (1 = off) */
    pk.batt_ctrl = 3;
    pk.irda_mode = 2;
    pk.screen_version = 1;

    pk.cpsr = MODE_SVC | FLAG_I | FLAG_F;
    pk.r[15] = 0;
    invalidate_fetch();
    update_interrupts();
}

void pks_set_bank(uint32_t bank, uint8_t *data) {
    if (pk.bank[bank] && pk.fetch_base >= pk.bank[bank] && pk.fetch_base < pk.bank[bank] + PKS_BANK_SIZE)
        invalidate_fetch();
    pk.bank[bank] = data;
}

void pks_set_docked(bool docked) {
    if (pk.docked == docked)
        return;
    pk.docked = docked;
    if (!docked && pk.selected) {
        pk.selected = false;
        pk.com_stat1 |= 2;
    }
    /* The docking interrupt comes on both edges. */
    raise_interrupt(INT_DOCK);
    pk.screen_version++;
}

void pks_set_buttons(uint8_t buttons) {
    pk.buttons = buttons & 0x1F;
    update_interrupts();
}

uint32_t pks_clock_hz(void) {
    return pk.clock_hz;
}

bool pks_is_halted(void) {
    return pk.halted;
}

bool pks_is_idle(void) {
    return pk.idle;
}

uint32_t PKS_FN(pks_run)(uint32_t cycles, uint32_t stop_events) {
    u32 total = 0;
    pk.events &= ~PKS_EVENT_POLL; /* an /ACK stays until it is taken */
    while (total < cycles) {
        const u32 left = cycles - total;
        check_pending_select();
        if (pk.halted) {
            /* Only the RTC runs while the clock is stopped, its interrupt or a
             * button wakes the CPU up. */
            u32 chunk = pk.clock_hz >> 8;
            if (chunk < 1)
                chunk = 1;
            if (chunk > left)
                chunk = left;
            advance_rtc_cycles(chunk);
            update_interrupts();
            total += chunk;
            continue;
        }

        const u32 slice = left < 32 ? left : 32;
        u32 used = cpu_run(slice, stop_events);
        if (pk.idle) {
            /* Nothing to do until an interrupt comes. */
            const u32 idle_slice = left < 256 ? left : 256;
            if (used < idle_slice)
                used = idle_slice;
        }
        if (used == 0)
            used = 1;
        advance(used);
        total += used;
        if (pk.uptime_cycles < 0x80000000u)
            pk.uptime_cycles += used;
        if (pk.events & stop_events)
            break;
    }
    return total;
}

/* The emulation lags behind the console, so a selection can come while the
 * kernel is still busy with the last command. It waits for /SEL to go high
 * at the end of each command (after a write: before and after programming
 * the flash) and would take the new selection for the end of the old one.
 * The kernel sees a selection that comes less than 5 ms after the last one
 * only once it is back in its idle loop. The console waits for the /ACK. */
static void PKS_FN(apply_select)(void) {
    TRACE("  [%08X] select shown (idle %d halted %d)\n", (unsigned)pk.instructions, pk.idle, pk.halted);
    pk.select_pending = false;
    pk.selected = true;
    pk.com_stat1 &= ~3u;
    pk.com_stat2 |= 2;
    pk.polled = false;
    update_com_interrupt();
    /* A byte that came meanwhile waits for the kernel to poll: it
     * acknowledges the flags when it takes the selection. */
}

/* The kernel polls COM_STAT1 or COM_STAT2 */
static void PKS_FN(com_polled)(void) {
    pk.polled = true;
    pk.events |= PKS_EVENT_POLL;
    if (pk.rx_queued >= 0 && pk.selected) {
        const uint8_t byte = (uint8_t)pk.rx_queued;
        pk.rx_queued = -1;
        pks_sio_deliver(byte); /* seen at the next poll */
    }
}

static void PKS_FN(check_pending_select)(void) {
    if (pk.select_pending && (pk.idle || pk.halted || pk.uptime_cycles - pk.deselect_uptime > pk.clock_hz / 200u))
        apply_select();
}

void pks_sio_select(bool selected) {
    if (selected) {
        if (pk.selected || pk.select_pending)
            return;
        if (pk.idle || pk.halted || pk.uptime_cycles - pk.deselect_uptime > pk.clock_hz / 200u)
            apply_select();
        else
            pk.select_pending = true;
        return;
    }
    if (pk.select_pending) {
        /* The kernel never saw it */
        pk.select_pending = false;
        pk.rx_queued = -1;
        return;
    }
    if (!pk.selected)
        return;
    pk.selected = false;
    pk.deselect_uptime = pk.uptime_cycles;
    pk.com_stat1 = (pk.com_stat1 & ~1u) | 2;
    update_com_interrupt();
}

bool pks_sio_selected(void) {
    return pk.selected || pk.select_pending;
}

bool pks_sio_waiting(void) {
    return pk.polled && !pk.select_pending;
}

void PKS_FN(pks_sio_deliver)(uint8_t byte) {
    if (pk.select_pending) {
        pk.rx_queued = byte;
        return;
    }
    pk.events &= ~PKS_EVENT_ACK; /* an /ACK answers the byte that came before it */
    pk.com_rx = byte;
    pk.com_stat1 |= 1;
    pk.com_stat2 |= 1;
    pk.polled = false;
    update_com_interrupt();
}

bool pks_ack_pending(void) {
    return (pk.events & PKS_EVENT_ACK) != 0;
}

int pks_take_ack(void) {
    pk.events &= ~PKS_EVENT_ACK;
    return pk.ack_tx;
}

void pks_get_screen(pks_screen_t *screen) {
    screen->led = (pk.iop_data & 2) == 0;
    screen->on = (pk.lcd_mode & 0x48) == 0x48;
    memset(screen->rows, 0, sizeof(screen->rows));
    if (!screen->on)
        return;

    /* Draw mode: which rows are on. */
    static const u8 first_row[8] = {0, 0, 8, 16, 24, 0, 8, 16};
    static const u8 num_rows[8] = {32, 8, 8, 8, 8, 16, 16, 16};
    const u32 mode = pk.lcd_mode & 7;

    /* Bit 7 turns the LCD by 180 degrees: the kernel sets it while docked,
     * for the unit lies upside down in the slot. The picture in VRAM is
     * upright, and the OLED does not turn, so the bit is ignored. */
    for (u32 y = first_row[mode]; y < (u32)first_row[mode] + num_rows[mode]; y++)
        screen->rows[y] = pk.vram[y];
}

static void run_cycles(u32 cycles) {
    while (cycles > 0) {
        const u32 ran = pks_run(cycles > 4096 ? 4096 : cycles, 0);
        cycles = ran >= cycles ? 0 : cycles - ran;
    }
}

int pks_sio_transfer(const uint8_t *in, uint8_t *out, int n) {
    const u32 timeout = pks_clock_hz() / 50; /* 20 ms a byte */
    int tx = -1, acked = 0;
    pks_sio_select(true);
    for (int i = 0; i < n; i++) {
        for (u32 c = 0; c < timeout && !pks_sio_waiting();)
            c += pks_run(32, PKS_EVENT_POLL);
        if (out)
            out[i] = tx < 0 ? 0xFF : (uint8_t)tx;
        pks_sio_deliver(in[i]);
        bool got = false;
        for (u32 c = 0; c < timeout && !got;) {
            c += pks_run(64, PKS_EVENT_ACK);
            got = pks_ack_pending();
        }
        if (!got)
            break;
        tx = pks_take_ack();
        acked++;
    }
    pks_sio_select(false);
    return acked;
}

bool pks_set_time(int year, int month, int day, int hour, int minute, int second) {
    /* Day of the week, 1 = Sunday (Sakamoto) */
    static const u8 t[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    int y = year - (month < 3);
    const int wday = (y + y / 4 - y / 100 + y / 400 + t[(month - 1) % 12] + day) % 7;

    /* Through the kernel, the way PS1/PS2 games set the clock (McxSetTime:
     * BU command 5Ch, FUNC 00h), so that the GUI and the century follow.
     * The kernel only listens while docked. */
    const uint8_t frame[14] = {0x81, 0x5C, 0x00, 0, 0,
                               to_bcd(day), to_bcd(month), to_bcd(year % 100), to_bcd(year / 100),
                               to_bcd(second > 59 ? 59 : second), to_bcd(minute), to_bcd(hour), (u8)(wday + 1),
                               0};
    const bool was_docked = pk.docked;
    if (!was_docked) {
        pks_set_docked(true);
        run_cycles(pks_clock_hz() / 10);
    }
    bool ok = false;
    for (int attempt = 0; attempt < 3 && !ok; attempt++) {
        if (attempt)
            run_cycles(pks_clock_hz() / 10);
        ok = pks_sio_transfer(frame, NULL, sizeof(frame)) == sizeof(frame) - 1;
    }
    run_cycles(pks_clock_hz() / 100);
    if (!was_docked)
        pks_set_docked(false);
    return ok;
}

uint32_t pks_uptime_cycles(void) {
    return pk.uptime_cycles;
}

uint32_t pks_screen_version(void) {
    return pk.screen_version;
}

uint64_t pks_instructions(void) {
    return pk.instructions;
}
