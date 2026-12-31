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
        printf("I tof %d %s 0x%02x %s\n", i + 1,
               info[i].state == TOF_OK ? "ok" : info[i].state == TOF_FAIL ? "fail" : "absent",
               info[i].state == TOF_ABSENT ? 0 : info[i].addr7, info[i].msg);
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
