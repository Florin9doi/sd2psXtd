/*
 * Host test of the PocketStation emulation with a real BIOS and card image.
 *   cc -O2 -I src/pocketstation tests/pocketstation/test_pks.c src/pocketstation/pks.c -o /tmp/pks
 *   ./pks BIOS.bin CARD.mcr
 * Transfers work like Core 1 on the device: a byte is delivered once the
 * kernel waits for it, the reply byte is the one loaded at the last /ACK.
 */
#include "pks.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint8_t bios[PKS_BIOS_SIZE];
static uint8_t flash[PKS_FLASH_SIZE];
static uint8_t orig[PKS_FLASH_SIZE];
static int sectors_written;
static int failures;

uint8_t *pks_host_load_bank(uint32_t bank) {
    return flash + bank * PKS_BANK_SIZE;
}

void pks_host_sector_written(uint32_t sector, const uint8_t *data) {
    (void)data;
    (void)sector;
    sectors_written++;
}

static uint64_t max_ack_instr, sum_ack_instr, acks;

/* Returns the number of bytes acknowledged. */
static int transfer(const uint8_t *in, uint8_t *out, int n) {
    int tx = -1;
    int acked = 0;
    pks_sio_select(true);
    for (int i = 0; i < n; i++) {
        for (int c = 0; c < 20000 && !pks_sio_waiting(); c += 4)
            pks_run(4, PKS_EVENT_POLL);
        out[i] = tx < 0 ? 0xFF : (uint8_t)tx;
        const uint64_t start = pks_instructions();
        pks_sio_deliver(in[i]);
        uint32_t c = 0;
        bool got = false;
        while (c < 400000) {
            c += pks_run(64, PKS_EVENT_ACK);
            if (pks_ack_pending()) {
                got = true;
                break;
            }
        }
        if (!got)
            break;
        tx = pks_take_ack();
        const uint64_t d = pks_instructions() - start;
        if (d > max_ack_instr)
            max_ack_instr = d;
        if (getenv("PERBYTE") && d > 100)
            printf("  byte %d (%02X): %llu instructions\n", i, in[i], (unsigned long long)d);
        sum_ack_instr += d;
        acks++;
        acked++;
    }
    for (int i = acked + 1; i < n; i++)
        out[i] = 0xFF;
    pks_sio_select(false);
    pks_run(20000, 0);
    return acked;
}

static void show_screen(void) {
    pks_screen_t s;
    pks_get_screen(&s);
    printf("LCD %s LED %s\n", s.on ? "on" : "off", s.led ? "on" : "off");
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++)
            putchar((s.rows[y] >> x) & 1 ? '#' : '.');
        putchar('\n');
    }
}

/* The kernel changes the CPU clock, so convert as it goes */
static void run_seconds(double s) {
    while (s > 0)
        s -= (double)pks_run(10000, 0) / pks_clock_hz();
}

static void hex(const char *what, const uint8_t *b, int n) {
    printf("%s:", what);
    for (int i = 0; i < n; i++)
        printf(" %02X", b[i]);
    printf("\n");
}

static void check(bool ok, const char *what) {
    printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok)
        failures++;
}

static void read_frame(int frame, uint8_t *data, bool *ok) {
    uint8_t in[140] = {0x81, 'R', 0, 0, (uint8_t)(frame >> 8), (uint8_t)frame};
    uint8_t out[140];
    const int acked = transfer(in, out, 140);
    /* out: FF 08 5A 5D 00 00 5C 5D MSB LSB data[128] CHK 47 */
    uint8_t chk = (uint8_t)(frame >> 8) ^ (uint8_t)frame;
    for (int i = 0; i < 128; i++)
        chk ^= out[10 + i];
    memcpy(data, out + 10, 128);
    *ok = acked >= 139 && out[2] == 0x5A && out[3] == 0x5D && out[6] == 0x5C && out[7] == 0x5D && out[138] == chk &&
          out[139] == 0x47;
    if (!*ok) {
        printf("acked %d\n", acked);
        hex("reply", out, 16);
        hex("tail", out + 130, 10);
    }
}

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: %s BIOS CARD\n", argv[0]);
        return 2;
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f || fread(bios, 1, sizeof(bios), f) != sizeof(bios))
        return 2;
    fclose(f);
    f = fopen(argv[2], "rb");
    if (!f || fread(flash, 1, sizeof(flash), f) != sizeof(flash))
        return 2;
    fclose(f);
    memcpy(orig, flash, sizeof(flash));

    pks_init(bios);
    pks_set_docked(true);
    clock_t t0 = clock();
    run_seconds(3);
    double host = (double)(clock() - t0) / CLOCKS_PER_SEC;
    printf("3 s emulated: %llu instructions, %.3f s host, clock %u Hz, halted %d\n",
           (unsigned long long)pks_instructions(), host, pks_clock_hz(), pks_is_halted());
    show_screen();

    /* 58h: get ID */
    {
        extern void pks_trace(int);
        pks_trace(getenv("TRACE") != NULL);
        uint8_t in[6] = {0x81, 0x58, 0, 0, 0, 0}, out[6];
        int a = transfer(in, out, 6);
        pks_trace(0);
        printf("58h acked %d ", a);
        hex("reply", out, 6);
    }
    /* Standard ID: 53h */
    {
        uint8_t in[10] = {0x81, 0x53}, out[10];
        int a = transfer(in, out, 10);
        printf("53h acked %d ", a);
        hex("reply", out, 10);
    }

    max_ack_instr = sum_ack_instr = acks = 0;
    bool all = true;
    for (int frame = 0; frame < 1024; frame += 37) {
        uint8_t data[128];
        bool ok;
        read_frame(frame, data, &ok);
        ok = ok && memcmp(data, flash + frame * 128, 128) == 0;
        if (!ok) {
            printf("frame %d mismatch\n", frame);
            all = false;
            break;
        }
    }
    check(all, "read frames");
    printf("instructions per byte: avg %.1f max %llu\n", acks ? (double)sum_ack_instr / acks : 0.0,
           (unsigned long long)max_ack_instr);

    /* Write frame 1023 (last frame of the last block) and read it back */
    {
        const int frame = 1023;
        uint8_t in[138] = {0x81, 'W', 0, 0, frame >> 8, frame & 0xFF}, out[138];
        uint8_t chk = (frame >> 8) ^ (frame & 0xFF);
        for (int i = 0; i < 128; i++) {
            in[6 + i] = (uint8_t)(i * 7 + 3);
            chk ^= in[6 + i];
        }
        in[134] = chk;
        int before = sectors_written;
        max_ack_instr = 0;
        int a = transfer(in, out, 138);
        printf("W acked %d, max instructions per byte %llu ", a, (unsigned long long)max_ack_instr);
        hex("tail", out + 134, 4);
        run_seconds(0.1);
        check(sectors_written > before && out[137] == 0x47, "write frame");
        uint8_t data[128];
        bool ok;
        read_frame(frame, data, &ok);
        check(ok && memcmp(data, in + 6, 128) == 0, "read back");
    }

    /* Buttons: press action, then see the screen */
    pks_set_buttons(PKS_BUTTON_ACTION);
    run_seconds(0.2);
    pks_set_buttons(0);
    run_seconds(1);
    show_screen();

    pks_set_docked(false);
    run_seconds(1);
    printf("undocked:\n");
    show_screen();

    /* Clock: set while undocked (docks for a moment), read back with
     * BU command 5Bh FUNC 00h: day month year century sec min hour dow */
    check(pks_set_time(2027, 1, 1, 17, 30, 0), "set time through the kernel");
    run_seconds(2.5);
    pks_set_docked(true);
    run_seconds(0.5);
    {
        uint8_t in[14] = {0x81, 0x5B, 0x00}, out[14];
        const int acked = transfer(in, out, 14);
        hex("get time", out, 14);
        /* Friday = 6; 2.5..4 s have passed */
        check(acked == 13 && out[5] == 0x01 && out[6] == 0x01 && out[7] == 0x27 && out[8] == 0x20 &&
                  out[9] >= 0x02 && out[9] <= 0x04 && out[10] == 0x30 && out[11] == 0x17 && out[12] == 6,
              "clock reads 2027-01-01 17:30:0x, Friday");
    }

    printf("%s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
