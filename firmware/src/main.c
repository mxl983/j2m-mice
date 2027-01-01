// j2m Pico 2 firmware: raw sensor telemetry + manual motor duty over USB serial.
// No control loop and no policy: the Pi decides everything; the Pico only reports and obeys.
//
// Pico -> Pi (text lines, USB CDC):
//   S <t_us> <enc1> <enc2> <adc_raw> <e1a> <e1b> <e2a> <e2b> <bad1> <bad2>
//     <gx> <gy> <gz> <ax> <ay> <az> <imu_ok> <dutyA> <dutyB> <int1> <noise>   50 Hz
//     enc = quadrature count, eXa/eXb = edges seen on each encoder pin, bad = impossible
//     transitions (both pins changed at once), gyro rad/s, accel m/s^2, duty -1000..1000,
//     int1 = rising edges seen on the IMU's INT1 pin (data ready, ~100 Hz when wired),
//     noise = bitmask E1A|E1B<<1|E2A<<2|E2B<<3|INT1<<4 of pins muted for an edge storm last second
//   F <sensor 1-6> <t_us> <16 distances mm> <16 statuses (255 = no target)>  per ToF frame
//   I <key> ...                                                              info / boot log
// Pi -> Pico:
//   M <dutyA> <dutyB>   motor duty -1000..1000 per TB6612 channel (stops after MOT_TIMEOUT_MS)
//   Z                   zero encoder counts
//   I                   print the info block again
//   T                   re-run ToF init
//   E <mask>            ToF sensors in use (bit 0 = S1, e.g. 57 = S1,S4,S5,S6), then re-init
//   D                   ToF wiring diagnostic ("I diag ..." lines), then re-init
//   B                   reboot into the USB bootloader (for flashing)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/structs/powman.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "imu.h"
#include "pico/bootrom.h"
#include "pico/stdlib.h"
#include "tof.h"

// ---------------- motors ----------------
static uint32_t pwm_wrap;
static int duty_a = 0, duty_b = 0;
static uint64_t last_cmd_us = 0;

static void motor_pin_out(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

static void pwm_pin(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_set_clkdiv(slice, 1.0f);
    pwm_set_wrap(slice, pwm_wrap);
    pwm_set_gpio_level(pin, 0);
    pwm_set_enabled(slice, true);
}

static void motors_init(void) {
    pwm_wrap = clock_get_hz(clk_sys) / MOT_PWM_HZ - 1;
    motor_pin_out(MOT_AIN1_PIN);
    motor_pin_out(MOT_AIN2_PIN);
    motor_pin_out(MOT_BIN1_PIN);
    motor_pin_out(MOT_BIN2_PIN);
    pwm_pin(MOT_PWMA_PIN);
    pwm_pin(MOT_PWMB_PIN);
}

static void motor_set(uint in1, uint in2, uint pwm, int duty) {
    if (duty > 1000) duty = 1000;
    if (duty < -1000) duty = -1000;
    if (duty == 0) {  // short brake
        gpio_put(in1, 1);
        gpio_put(in2, 1);
        pwm_set_gpio_level(pwm, 0);
        return;
    }
    gpio_put(in1, duty > 0);
    gpio_put(in2, duty < 0);
    pwm_set_gpio_level(pwm, (uint32_t)abs(duty) * (pwm_wrap + 1) / 1000);
}

static void motors_set(int a, int b) {
    duty_a = a < -1000 ? -1000 : a > 1000 ? 1000 : a;
    duty_b = b < -1000 ? -1000 : b > 1000 ? 1000 : b;
    motor_set(MOT_AIN1_PIN, MOT_AIN2_PIN, MOT_PWMA_PIN, duty_a);
    motor_set(MOT_BIN1_PIN, MOT_BIN2_PIN, MOT_PWMB_PIN, duty_b);
}

// ---------------- encoders ----------------
typedef struct {
    uint pin_a, pin_b;
    volatile int32_t count;
    volatile uint32_t edges_a, edges_b, bad;
    volatile uint8_t state;
} encoder_t;

static encoder_t enc[2] = {{ENC1_A_PIN, ENC1_B_PIN}, {ENC2_A_PIN, ENC2_B_PIN}};
static const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static volatile uint32_t imu_int1_edges = 0;

// Edge-storm guard: a floating or noisy input can fire interrupts faster than anything else can
// run (USB included), which makes the Pico drop off the host. A real encoder channel gives < 10
// edges per ms at full wheel speed, so a pin with more than STORM_EDGES in 1 ms is muted; the
// main loop reports it ("I noise ...") and re-arms it once a second.
#define STORM_EDGES 50
#define N_GPIO 48
static uint32_t win_start[N_GPIO];
static uint16_t win_edges[N_GPIO];
static volatile uint32_t muted_mask = 0;  // bit per GPIO, set by the IRQ

static bool storm(uint gpio) {
    uint32_t now = time_us_32();
    if (now - win_start[gpio] > 1000) { win_start[gpio] = now; win_edges[gpio] = 0; }
    if (++win_edges[gpio] <= STORM_EDGES) return false;
    gpio_set_irq_enabled(gpio, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
    muted_mask |= 1u << gpio;
    return true;
}

// One GPIO callback per core in the SDK: encoders and the IMU's INT1 share it.
static void enc_irq(uint gpio, uint32_t events) {
    if (gpio < N_GPIO && storm(gpio)) return;
    if (gpio == IMU_INT1_PIN) {
        if (events & GPIO_IRQ_EDGE_RISE) imu_int1_edges++;
        return;
    }
    for (int i = 0; i < 2; i++) {
        encoder_t *e = &enc[i];
        if (gpio != e->pin_a && gpio != e->pin_b) continue;
        if (gpio == e->pin_a) e->edges_a++;
        else e->edges_b++;
        uint8_t s = (gpio_get(e->pin_a) << 1) | gpio_get(e->pin_b);
        uint8_t idx = (e->state << 2) | s;
        if (s != e->state) {
            if (QDEC[idx] == 0) e->bad++;
            else e->count += QDEC[idx];
        }
        e->state = s;
    }
}

static void encoders_init(void) {
    for (int i = 0; i < 2; i++) {
        uint pins[2] = {enc[i].pin_a, enc[i].pin_b};
        for (int k = 0; k < 2; k++) {
            gpio_init(pins[k]);
            gpio_set_dir(pins[k], GPIO_IN);
            gpio_pull_up(pins[k]);  // most N20 Hall encoders are open-collector
        }
    }
    sleep_us(100);
    for (int i = 0; i < 2; i++) {
        enc[i].state = (gpio_get(enc[i].pin_a) << 1) | gpio_get(enc[i].pin_b);
        gpio_set_irq_enabled_with_callback(enc[i].pin_a, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &enc_irq);
        gpio_set_irq_enabled(enc[i].pin_b, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    }
    gpio_init(IMU_INT1_PIN);
    gpio_set_dir(IMU_INT1_PIN, GPIO_IN);
    gpio_set_irq_enabled(IMU_INT1_PIN, GPIO_IRQ_EDGE_RISE, true);
}

static const uint WATCHED_PINS[5] = {ENC1_A_PIN, ENC1_B_PIN, ENC2_A_PIN, ENC2_B_PIN, IMU_INT1_PIN};
static const char *WATCHED_NAMES[5] = {"E1A", "E1B", "E2A", "E2B", "INT1"};
static uint32_t noise_bits = 0;  // bit k = WATCHED_PINS[k] was muted during the last second

static void service_noise(void) {  // once a second
    uint32_t m = muted_mask, bits = 0;
    for (int k = 0; k < 5; k++) {
        uint pin = WATCHED_PINS[k];
        if (!(m & (1u << pin))) continue;
        bits |= 1u << k;
        printf("I noise %s GP%u edge storm: muted for 1 s (floating or noisy wire)\n", WATCHED_NAMES[k], pin);
        uint32_t irq = (pin == IMU_INT1_PIN) ? GPIO_IRQ_EDGE_RISE : (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
        uint32_t save = save_and_disable_interrupts();
        muted_mask &= ~(1u << pin);
        restore_interrupts(save);
        gpio_acknowledge_irq(pin, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
        gpio_set_irq_enabled(pin, irq, true);
    }
    noise_bits = bits;
}

static void encoders_zero(void) {
    uint32_t s = save_and_disable_interrupts();
    for (int i = 0; i < 2; i++) enc[i].count = enc[i].edges_a = enc[i].edges_b = enc[i].bad = 0;
    restore_interrupts(s);
}

// ---------------- I2C / info ----------------
static void i2c_scan_print(void) {
    printf("I scan");
    for (uint8_t a = 0x08; a < 0x78; a++) {
        uint8_t b;
        if (i2c_read_timeout_us(I2C_PORT, a, &b, 1, false, 2000) == 1) printf(" 0x%02x", a);
    }
    printf("\n");
}

static char reset_reason[48] = "?";

static void read_reset_reason(void) {
    uint32_t r = powman_hw->chip_reset;
    uint32_t wd_count = watchdog_hw->scratch[0];  // survives watchdog resets, cleared at power-on
    if (watchdog_enable_caused_reboot()) {
        watchdog_hw->scratch[0] = ++wd_count;
        snprintf(reset_reason, sizeof reset_reason, "watchdog (%lu since power-on)", (unsigned long)wd_count);
    } else {
        watchdog_hw->scratch[0] = 0;
        const char *why = (r & POWMAN_CHIP_RESET_HAD_BOR_BITS) ? "brownout (supply dipped)"
                          : (r & POWMAN_CHIP_RESET_HAD_POR_BITS) ? "power-on"
                          : (r & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) ? "RUN pin"
                          : (r & POWMAN_CHIP_RESET_HAD_RESCUE_BITS) ? "rescue"
                          : "software/flash";
        snprintf(reset_reason, sizeof reset_reason, "%s", why);
    }
}

static void print_info(void) {
    printf("I fw %s\n", FW_VERSION);
    printf("I reset %s\n", reset_reason);
    printf("I i2c_hz %lu\n", (unsigned long)tof_i2c_hz());
    i2c_scan_print();
    printf("I imu %s %s\n", imu_name(), imu_where());
    for (int i = 0; i < TOF_COUNT; i++) {
        const tof_info_t *t = tof_info(i);
        printf("I tof %d %s 0x%02x %s\n", i + 1, tof_state_name(t->state), t->addr7, t->msg);
    }
    printf("I tof_mask 0x%02x\n", tof_mask());
    printf("I ready\n");
}

static void boot_sensors(void) {
    printf("I boot %s\n", FW_VERSION);
    for (int i = 0; i < TOF_COUNT; i++) {  // all ToF off the bus while probing for the IMU
        gpio_init(TOF_LPN_PINS[i]);
        gpio_set_dir(TOF_LPN_PINS[i], GPIO_OUT);
        gpio_put(TOF_LPN_PINS[i], 0);
    }
    sleep_ms(20);
    i2c_set_baudrate(I2C_PORT, I2C_SLOW_HZ);
    imu_detect();
    printf("I imu_detect %s %s\n", imu_name(), imu_where());
    tof_init_all();
    print_info();
}

// ---------------- commands ----------------
static char line[64];
static int line_len = 0;

static void handle_line(void) {
    line[line_len] = 0;
    char *p = line;
    while (*p == ' ') p++;
    switch (*p) {
        case 'M': {
            char *end;
            long a = strtol(p + 1, &end, 10);
            long b = strtol(end, NULL, 10);
            motors_set((int)a, (int)b);
            last_cmd_us = time_us_64();
            break;
        }
        case 'Z': encoders_zero(); printf("I zeroed\n"); break;
        case 'I': print_info(); break;
        case 'T': motors_set(0, 0); watchdog_disable(); tof_stop_all(); boot_sensors(); watchdog_enable(WATCHDOG_MS, true); break;
        case 'E': {
            long m = strtol(p + 1, NULL, 0);
            motors_set(0, 0); watchdog_disable(); tof_stop_all();
            tof_set_mask((uint8_t)m);
            boot_sensors(); watchdog_enable(WATCHDOG_MS, true);
            break;
        }
        case 'D': motors_set(0, 0); watchdog_disable(); tof_diag(); boot_sensors(); watchdog_enable(WATCHDOG_MS, true); break;
        case 'B': motors_set(0, 0); watchdog_disable(); tof_stop_all(); sleep_ms(50); reset_usb_boot(0, 0); break;
        default: break;
    }
}

static void poll_commands(void) {
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (c == '\n' || c == '\r') {
            if (line_len) handle_line();
            line_len = 0;
        } else if (line_len < (int)sizeof(line) - 1) {
            line[line_len++] = (char)c;
        }
    }
}

int main(void) {
    read_reset_reason();
    motors_init();  // first: driver pins in a known state (brake) as early as possible
    motors_set(0, 0);
    stdio_init_all();
    encoders_init();
    adc_init();
    adc_gpio_init(ADC_PIN);
    adc_select_input(ADC_INPUT);

    i2c_init(I2C_PORT, I2C_SLOW_HZ);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    sleep_ms(500);  // let the sensors power up and give the host a moment to open the port
    boot_sensors();
    watchdog_enable(WATCHDOG_MS, true);  // after the slow ToF firmware uploads

    uint64_t next = time_us_64();
    float g[3] = {0}, a[3] = {0};
    uint64_t next_noise = time_us_64() + 1000000;
    while (true) {
        watchdog_update();
        poll_commands();
        uint64_t now = time_us_64();
        if ((duty_a || duty_b) && now - last_cmd_us > MOT_TIMEOUT_MS * 1000ull) motors_set(0, 0);
        if (now >= next) {
            next += STATUS_PERIOD_US;
            if (now > next) next = now + STATUS_PERIOD_US;  // fell behind (e.g. ToF re-init)
            bool imu_ok = imu_present() && imu_read(g, a);
            uint16_t adc_raw = adc_read();
            printf("S %llu %ld %ld %u %lu %lu %lu %lu %lu %lu %.4f %.4f %.4f %.3f %.3f %.3f %d %d %d %lu %lu\n",
                   (unsigned long long)now, (long)enc[0].count, (long)enc[1].count, adc_raw,
                   (unsigned long)enc[0].edges_a, (unsigned long)enc[0].edges_b, (unsigned long)enc[1].edges_a,
                   (unsigned long)enc[1].edges_b, (unsigned long)enc[0].bad, (unsigned long)enc[1].bad,
                   g[0], g[1], g[2], a[0], a[1], a[2], imu_ok ? 1 : 0, duty_a, duty_b,
                   (unsigned long)imu_int1_edges, (unsigned long)noise_bits);
        }
        if (now >= next_noise) { next_noise = now + 1000000; service_noise(); }
        tof_poll();
    }
}
