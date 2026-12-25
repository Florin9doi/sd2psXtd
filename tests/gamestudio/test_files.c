/* Core 0 of Game Studio mode: selecting, loading and saving cartridges, with a
 * directory of the host as SD card. The bus is replaced. */
#include <assert.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "bigmem.h"
static uint32_t now_us;
static uint32_t time_us_32(void);
static uint64_t time_us_64(void);
static void sleep_ms(uint32_t ms) { now_us += ms * 1000u; }
#define SIM_H_TIME
#include "gamestudio.c"
static uint32_t time_us_32(void) { return now_us; }
static uint64_t time_us_64(void) { return now_us; }

uint8_t cache[BIGMEM_CACHE_MIN_BYTES];
gs_stats_t gs_stats;

static uint8_t memory[8u << 20];
void psram_read(uint32_t addr, void *buf, size_t len) { assert(addr + len <= sizeof(memory)); memcpy(buf, &memory[addr], len); }
void psram_write(uint32_t addr, void *buf, size_t len) { assert(addr + len <= sizeof(memory)); memcpy(&memory[addr], buf, len); }

static bool requested = true, reset_blocked;
bool settings_get_gamestudio(void) { return requested; }
void settings_set_gamestudio(bool enabled) { requested = enabled; }
void settings_save_gamestudio(void) {}
int settings_get_usb_mode(bool current) { (void)current; return USB_MODE_UART; }
void usb_session_set_reset_blocked(bool blocked) { reset_blocked = blocked; }

static gb_cart_t *bus_cart;
static bool bus_running;
void gs_bus_start(void) { bus_running = true; bus_cart = NULL; }
void gs_bus_stop(void) { bus_running = false; }
bool gs_bus_set_cart(gb_cart_t *c) { assert(bus_running); bus_cart = c; return true; }

/* SD card */
static struct { FILE *file; DIR *dir; char name[300]; } fds[16];
static bool write_fails;
static const char *host(const char *path) {
    static char buf[2][400];
    static int n;
    n ^= 1;
    snprintf(buf[n], sizeof(buf[n]), ".%s", path);
    return buf[n];
}
static int new_fd(void) { for (int i = 0; i < 16; i++) if (!fds[i].file && !fds[i].dir) return i; abort(); }
bool sd_is_initialized(void) { return true; }
int sd_mkdir(const char *p) { mkdir(host(p), 0755); return 0; }
int sd_exists(const char *p) { return access(host(p), F_OK) == 0; }
int sd_remove(const char *p) { return remove(host(p)); }
int sd_rename(const char *a, const char *b) { return sd_exists(b) ? -1 : rename(host(a), host(b)); }
int sd_open(const char *p, int flags) {
    const int fd = new_fd();
    if (!(flags & O_CREAT) && (fds[fd].dir = opendir(host(p)))) return fd;
    fds[fd].file = fopen(host(p), flags & O_CREAT ? "wb" : "rb");
    return fds[fd].file ? fd : -1;
}
int sd_close(int fd) {
    assert(fds[fd].file || fds[fd].dir);
    if (fds[fd].file) fclose(fds[fd].file);
    if (fds[fd].dir) closedir(fds[fd].dir);
    memset(&fds[fd], 0, sizeof(fds[fd]));
    return 0;
}
int sd_read(int fd, void *buf, size_t n) { return (int)fread(buf, 1, n, fds[fd].file); }
int sd_write(int fd, void *buf, size_t n) { return write_fails ? -1 : (int)fwrite(buf, 1, n, fds[fd].file); }
uint64_t sd_filesize64(int fd) { struct stat s; fstat(fileno(fds[fd].file), &s); return (uint64_t)s.st_size; }
int sd_filesize(int fd) { return (int)sd_filesize64(fd); }
int sd_iterate_dir(int dir, int it) {
    (void)it;
    struct dirent *e;
    do { if (!(e = readdir(fds[dir].dir))) return -1; } while (e->d_name[0] == '.' && strlen(e->d_name) < 3);
    char path[400];
    snprintf(path, sizeof(path), "." DIRECTORY "/%s", e->d_name);
    const int fd = new_fd();
    if (!(fds[fd].dir = opendir(path))) fds[fd].file = fopen(path, "rb");
    snprintf(fds[fd].name, sizeof(fds[fd].name), "%s", e->d_name);
    return fd;
}
size_t sd_get_name(int fd, char *n, size_t size) { if (strlen(fds[fd].name) >= size) return 0; strcpy(n, fds[fd].name); return strlen(n); }
bool sd_is_dir(int fd) { return fds[fd].dir != NULL; }

static void make_rom(const char *file, uint8_t type, uint8_t ram, uint32_t size) {
    uint8_t *rom = malloc(size);
    for (uint32_t i = 0; i < size; i++) rom[i] = (uint8_t)(i * 7 + (i >> 14));
    if (size > 0x149) { rom[0x147] = type; rom[0x149] = ram; }
    char path[300];
    snprintf(path, sizeof(path), "." DIRECTORY "/%s", file);
    FILE *f = fopen(path, "wb"); assert(f); fwrite(rom, 1, size, f); fclose(f); free(rom);
}
static long size_of(const char *file) {
    char path[300]; struct stat s;
    snprintf(path, sizeof(path), "." DIRECTORY "/%s", file);
    return stat(path, &s) ? -1 : (long)s.st_size;
}
static void spin(void) { do { now_us += 1000; assert(gamestudio_task()); } while (state == GAMESTUDIO_LOADING); }
static void wait_ms(uint32_t ms) { while (ms--) { now_us += 1000; assert(gamestudio_task()); } }
static void poke(uint16_t a, uint8_t v) { gb_cart_write(bus_cart, a, &v, 1); }
static uint8_t peek(uint16_t a) { uint8_t v; gb_cart_read(bus_cart, a, &v, 1); return v; }
static void start(void) { gamestudio_init(); spin(); }
static void check_files(void) { for (int i = 0; i < 16; i++) assert(!fds[i].file && !fds[i].dir); }

int main(void) {
    /* Nothing on the card: an empty flash cartridge */
    start();
    assert(state == GAMESTUDIO_READY && is_flash && bus_cart->flash && !strcmp(name, GAMESTUDIO_FLASH_NAME));
    wait_ms(1500);
    assert(size_of(GAMESTUDIO_FLASH_NAME) == -1);

    uint8_t data[0x100];
    memset(data, 0x5A, sizeof(data));
    gb_cart_erase_flash(bus_cart);
    gb_cart_program_flash(bus_cart, 0x8000, data, sizeof(data));
    wait_ms(900);
    assert(reset_blocked && size_of(GAMESTUDIO_FLASH_NAME) == -1);
    wait_ms(200);
    assert(!reset_blocked && size_of(GAMESTUDIO_FLASH_NAME) == 0x10000);
    check_files();

    /* Order, and files that are no cartridges */
    make_rom("b clock.gbc", 0x10, 3, 0x80000);
    make_rom("A game.GB", 0x03, 2, 0x40000);
    make_rom("huge.gb", 0x19, 0, 0x400001);
    make_rom("tiny.gb", 0x00, 0, 0x100);
    make_rom(".hidden.gb", 0x00, 0, 0x8000);
    make_rom("readme.txt", 0x00, 0, 0x8000);
    mkdir("." DIRECTORY "/dir.gb", 0755);
    static const struct { const char *name; gamestudio_state_t state; } order[] = {
        {"A game.GB", GAMESTUDIO_READY}, {"b clock.gbc", GAMESTUDIO_READY}, {"huge.gb", GAMESTUDIO_ERROR},
        {"tiny.gb", GAMESTUDIO_ERROR}, {GAMESTUDIO_FLASH_NAME, GAMESTUDIO_READY}};
    for (unsigned i = 0; i < 5; i++) {
        gamestudio_step(1); wait_ms(1); spin();
        assert(!strcmp(name, order[i].name) && state == order[i].state && (bus_cart != NULL) == (state == GAMESTUDIO_READY));
    }
    assert(peek(0) == 0xFF && memory[0x8000] == 0x5A && memory[0x10000] == 0xFF);
    for (unsigned i = 4; i-- > 0;) {
        gamestudio_step(-1); wait_ms(1); spin();
        assert(!strcmp(name, order[i].name));
    }
    assert(!strcmp(info, "MBC1 256KB+Save") && peek(0x4000) == 1 && peek(0xA000) == 0xFF);
    check_files();

    /* Saved when the RAM is disabled */
    poke(0, 0x0A); poke(0xA123, 0x42);
    wait_ms(100);
    assert(size_of("A game.sav") == -1);
    poke(0, 0);
    wait_ms(1);
    assert(size_of("A game.sav") == 0x2000 && size_of("A game.sav.new") == -1);
    /* A failed save is kept and repeated */
    write_fails = true;
    poke(0, 0x0A); poke(0xA124, 0x43); poke(0, 0);
    wait_ms(1);
    assert(save_failed && is_unsaved() && size_of("A game.sav") == 0x2000);
    write_fails = false;
    wait_ms(5100);
    assert(!save_failed && !is_unsaved());

    /* Changed without disabling the RAM, then another cartridge */
    poke(0, 0x0A); poke(0xA000, 0x44);
    gamestudio_select("b clock.gbc"); wait_ms(1); spin();
    assert(cart.has_clock && cart.ram_size == 0x8000);
    poke(0, 0x0A); poke(0x4000, 0x08); poke(0xA000, 30); poke(0, 0);
    wait_ms(1);
    assert(size_of("b clock.sav") == 0x8000 + 48);

    /* Started again: same cartridge, saves restored, the clock did not run */
    requested = false;
    assert(!gamestudio_task());
    gamestudio_deinit();
    assert(!bus_running && !reset_blocked);
    check_files();
    requested = true;
    now_us += 10000000;
    start();
    assert(!strcmp(name, "b clock.gbc"));
    poke(0, 0x0A); poke(0x4000, 0x08); poke(0x6000, 0); poke(0x6000, 1);
    assert(peek(0xA000) == 30);

    /* Power lost while the old save was replaced */
    assert(rename("." DIRECTORY "/A game.sav", "." DIRECTORY "/A game.sav.new") == 0);
    gamestudio_select("A game.GB"); wait_ms(1); spin();
    poke(0, 0x0A);
    assert(peek(0xA000) == 0x44 && peek(0xA123) == 0x42 && peek(0xA124) == 0x43);
    assert(size_of("A game.sav") == 0x2000);
    /* An incomplete first save is not used */
    assert(remove("." DIRECTORY "/A game.sav") == 0);
    make_rom("A game.sav.new", 0, 0, 0x1000);
    gamestudio_select("A game.GB"); wait_ms(1); spin();
    poke(0, 0x0A);
    assert(peek(0xA000) == 0xFF && size_of("A game.sav") == -1);

    gamestudio_select("missing.gb"); wait_ms(1); spin();
    assert(state == GAMESTUDIO_ERROR && !bus_cart);
    requested = false;
    gamestudio_deinit();
    check_files();
    puts("Game Studio files: OK");
    return 0;
}
