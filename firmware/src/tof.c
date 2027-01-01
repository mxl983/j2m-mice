#include "tof.h"

#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include "vl53l5cx_api.h"

static VL53L5CX_Configuration dev[TOF_COUNT];
static VL53L5CX_ResultsData res;
static tof_info_t info[TOF_COUNT];
static uint32_t i2c_hz = I2C_FAST_HZ;
static int rr = 0;
static uint8_t mask = TOF_ENABLE_DEFAULT;

void tof_set_mask(uint8_t m) { mask = m & ((1u << TOF_COUNT) - 1); }
uint8_t tof_mask(void) { return mask; }
const char *tof_state_name(tof_state_t s) {
    return s == TOF_OK ? "ok" : s == TOF_FAIL ? "fail" : s == TOF_OFF ? "off" : "absent";
}

const tof_info_t *tof_info(int i) { return &info[i]; }
uint32_t tof_i2c_hz(void) { return i2c_hz; }

static uint8_t alive_at(int i, uint16_t addr8) {
    uint8_t ok = 0;
    dev[i].platform.address = addr8;
    if (vl53l5cx_is_alive(&dev[i], &ok)) return 0;
    return ok;
}

// LPN low on all -> raise one at a time -> give each its own address.
static void assign_addresses(void) {
    for (int i = 0; i < TOF_COUNT; i++) {
        gpio_init(TOF_LPN_PINS[i]);
        gpio_set_dir(TOF_LPN_PINS[i], GPIO_OUT);
        gpio_put(TOF_LPN_PINS[i], 0);
    }
    sleep_ms(20);
    for (int i = 0; i < TOF_COUNT; i++) {
        uint8_t target = TOF_ADDR_BASE + i;
        if (!(mask & (1u << i))) {  // disabled: LPN stays low, never touched
            info[i] = (tof_info_t){TOF_OFF, 0, "disabled", 0, 0};
            printf("I tof_addr %d off\n", i + 1);
            continue;
        }
        info[i] = (tof_info_t){TOF_ABSENT, 0, "no answer at 0x29 or new address", 0, 0};
        gpio_put(TOF_LPN_PINS[i], 1);
        sleep_ms(20);
        if (alive_at(i, VL53L5CX_DEFAULT_I2C_ADDRESS)) {
            if (vl53l5cx_set_i2c_address(&dev[i], target << 1) == 0 && alive_at(i, target << 1)) {
                info[i].state = TOF_OK;
            } else {
                info[i].msg = "address change failed";
            }
        } else if (alive_at(i, target << 1)) {
            info[i].state = TOF_OK;  // kept its address from an earlier boot (sensors not power-cycled)
        }
        if (info[i].state == TOF_OK) {
            info[i].addr7 = target;
            info[i].msg = "";
        } else {
            gpio_put(TOF_LPN_PINS[i], 0);  // keep it off the bus so it can't clash at 0x29
        }
        printf("I tof_addr %d %s 0x%02x\n", i + 1, info[i].state == TOF_OK ? "ok" : "absent", target);
    }
}

static int start_one(int i) {
    uint8_t st = 0;
    printf("I tof_init %d uploading\n", i + 1);
    st |= vl53l5cx_init(&dev[i]);
    if (st) { info[i].msg = "firmware upload failed"; return 0; }
    st |= vl53l5cx_set_resolution(&dev[i], TOF_RESOLUTION);
    st |= vl53l5cx_set_ranging_frequency_hz(&dev[i], TOF_FREQ_HZ);
    st |= vl53l5cx_set_ranging_mode(&dev[i], VL53L5CX_RANGING_MODE_CONTINUOUS);
    if (st) { info[i].msg = "config failed"; return 0; }
    if (vl53l5cx_start_ranging(&dev[i])) { info[i].msg = "start failed"; return 0; }
    info[i].msg = "";
    return 1;
}

int tof_init_all(void) {
    i2c_hz = I2C_FAST_HZ;
    i2c_set_baudrate(I2C_PORT, i2c_hz);
    assign_addresses();
    int n = 0, failed = 0;
    for (int i = 0; i < TOF_COUNT; i++) {
        if (info[i].state != TOF_OK) continue;
        if (start_one(i)) n++;
        else { info[i].state = TOF_FAIL; failed++; }
    }
    if (failed) {  // long wires / many pull-ups: retry the failures slower
        i2c_hz = I2C_SLOW_HZ;
        i2c_set_baudrate(I2C_PORT, i2c_hz);
        printf("I tof_retry %d sensors at %lu Hz\n", failed, (unsigned long)i2c_hz);
        for (int i = 0; i < TOF_COUNT; i++) {
            if (info[i].state != TOF_FAIL) continue;
            if (start_one(i)) { info[i].state = TOF_OK; n++; }
        }
    }
    for (int i = 0; i < TOF_COUNT; i++)
        printf("I tof %d %s 0x%02x %s\n", i + 1, tof_state_name(info[i].state),
               info[i].state == TOF_ABSENT || info[i].state == TOF_OFF ? 0 : info[i].addr7, info[i].msg);
    return n;
}

void tof_stop_all(void) {
    for (int i = 0; i < TOF_COUNT; i++)
        if (info[i].state == TOF_OK) vl53l5cx_stop_ranging(&dev[i]);
}

void tof_poll(void) {
    for (int k = 0; k < TOF_COUNT; k++) {
        int i = rr;
        rr = (rr + 1) % TOF_COUNT;
        if (info[i].state != TOF_OK) continue;
        uint8_t ready = 0;
        if (vl53l5cx_check_data_ready(&dev[i], &ready)) { info[i].errors++; return; }
        if (!ready) return;
        uint64_t t = time_us_64();
        if (vl53l5cx_get_ranging_data(&dev[i], &res)) { info[i].errors++; return; }
        info[i].frames++;
        // F <sensor 1-6> <t_us> <zones x distance mm> <zones x status; 255 = no target>
        printf("F %d %llu", i + 1, (unsigned long long)t);
        for (int z = 0; z < TOF_RESOLUTION; z++) printf(" %d", res.distance_mm[z]);
        for (int z = 0; z < TOF_RESOLUTION; z++)
            printf(" %d", res.nb_target_detected[z] ? res.target_status[z] : 255);
        printf("\n");
        return;
    }
}

// ---------------- wiring diagnostic ("D" command) ----------------
// Leaves every LPN low; the caller re-runs tof_init_all() afterwards.

static int scan_tof_addrs(uint8_t *found, int max) {  // 0x29 and our 0x30.. range only
    int n = 0;
    for (uint8_t a = 0x29; a < TOF_ADDR_BASE + TOF_COUNT; a++) {
        if (a > 0x29 && a < TOF_ADDR_BASE) continue;
        uint8_t b;
        if (i2c_read_timeout_us(I2C_PORT, a, &b, 1, false, 2000) == 1 && n < max) found[n++] = a;
    }
    return n;
}

// Is something on the far end of this LPN wire pulling it up? A powered breakout normally has a
// pull-up on LPN; a loose wire (or an unpowered board) leaves the pin low.
static bool lpn_pulled_up(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);  // discharge first (also avoids the RP2350 pull-down latch erratum)
    sleep_ms(2);
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);
    sleep_ms(5);
    bool high = gpio_get(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
    return high;
}

void tof_diag(void) {
    uint8_t found[8];
    bool sense[TOF_COUNT];
    int alone[TOF_COUNT];
    tof_stop_all();
    i2c_set_baudrate(I2C_PORT, I2C_SLOW_HZ);
    for (int i = 0; i < TOF_COUNT; i++) {
        gpio_init(TOF_LPN_PINS[i]);
        gpio_set_dir(TOF_LPN_PINS[i], GPIO_OUT);
        gpio_put(TOF_LPN_PINS[i], 0);
    }
    sleep_ms(20);

    int n = scan_tof_addrs(found, 8);
    printf("I diag all_lpn_low:");
    for (int k = 0; k < n; k++) printf(" 0x%02x", found[k]);
    printf(n ? "  <- a sensor ignores its LPN (LPN wire loose or on the wrong pin)\n" : " none (good)\n");

    int sensed_any = 0;
    for (int i = 0; i < TOF_COUNT; i++) {
        sense[i] = lpn_pulled_up(TOF_LPN_PINS[i]);
        sensed_any += sense[i];
        gpio_put(TOF_LPN_PINS[i], 1);
        sleep_ms(20);
        int m = scan_tof_addrs(found, 8);
        alone[i] = m ? found[0] : 0;
        printf("I diag S%d lpn=GP%u lpn_pullup=%s alone:", i + 1, TOF_LPN_PINS[i], sense[i] ? "yes" : "no");
        for (int k = 0; k < m; k++) printf(" 0x%02x", found[k]);
        printf(m ? "\n" : " none\n");
        gpio_put(TOF_LPN_PINS[i], 0);
        sleep_ms(5);
    }

    for (int i = 0; i < TOF_COUNT; i++) {
        const char *v;
        if (alone[i]) v = "answers: wiring OK";
        else if (sense[i]) v = "LPN wire and board power OK but no I2C answer: check its SDA (GP8), SCL (GP9) and GND";
        else if (sensed_any) v = "LPN pin not pulled up like the others: check its LPN wire, then its VIN (3V3) and GND";
        else v = "no answer (LPN sensing not possible with these boards): check LPN, VIN, GND, SDA, SCL";
        printf("I diag S%d verdict: %s\n", i + 1, v);
    }
}
