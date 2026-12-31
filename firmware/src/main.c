// j2m Pico 2 firmware, step 1: raw sensor telemetry + manual motor duty over USB serial.
// No control loop and no policy: the Pi decides everything; the Pico only reports and obeys.
//
// Pico -> Pi (text lines, USB CDC):
//   S <t_us> <enc1> <enc2> <adc_raw> <e1a> <e1b> <e2a> <e2b> <bad1> <bad2>
//     <gx> <gy> <gz> <ax> <ay> <az> <imu_ok> <dutyA> <dutyB> <int1>           50 Hz
//     enc = quadrature count, eXa/eXb = edges seen on each encoder pin, bad = impossible
//     transitions (both pins changed at once), gyro rad/s, accel m/s^2, duty -1000..1000,
//     int1 = rising edges seen on the IMU's INT1 pin (data ready, ~100 Hz when wired)
//   F <sensor 1-6> <t_us> <16 distances mm> <16 statuses (255 = no target)>  per ToF frame
//   I <key> ...                                                              info / boot log
// Pi -> Pico:
//   M <dutyA> <dutyB>   motor duty -1000..1000 per TB6612 channel (stops after MOT_TIMEOUT_MS)
//   Z                   zero encoder counts
//   I                   print the info block again
//   T                   re-run ToF init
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
#include "hardware/sync.h"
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

// One GPIO callback per core in the SDK: encoders and the IMU's INT1 share it.
static void enc_irq(uint gpio, uint32_t events) {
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

static void print_info(void) {
    printf("I fw %s\n", FW_VERSION);
    printf("I i2c_hz %lu\n", (unsigned long)tof_i2c_hz());
    i2c_scan_print();
    printf("I imu %s %s\n", imu_name(), imu_where());
    for (int i = 0; i < TOF_COUNT; i++) {
        const tof_info_t *t = tof_info(i);
        printf("I tof %d %s 0x%02x %s\n", i + 1,
               t->state == TOF_OK ? "ok" : t->state == TOF_FAIL ? "fail" : "absent", t->addr7, t->msg);
    }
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
        case 'T': motors_set(0, 0); tof_stop_all(); boot_sensors(); break;
        case 'D': motors_set(0, 0); tof_diag(); boot_sensors(); break;
        case 'B': motors_set(0, 0); tof_stop_all(); sleep_ms(50); reset_usb_boot(0, 0); break;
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

    uint64_t next = time_us_64();
    float g[3] = {0}, a[3] = {0};
    while (true) {
        poll_commands();
        uint64_t now = time_us_64();
        if ((duty_a || duty_b) && now - last_cmd_us > MOT_TIMEOUT_MS * 1000ull) motors_set(0, 0);
        if (now >= next) {
            next += STATUS_PERIOD_US;
            if (now > next) next = now + STATUS_PERIOD_US;  // fell behind (e.g. ToF re-init)
            bool imu_ok = imu_present() && imu_read(g, a);
            uint16_t adc_raw = adc_read();
            printf("S %llu %ld %ld %u %lu %lu %lu %lu %lu %lu %.4f %.4f %.4f %.3f %.3f %.3f %d %d %d %lu\n",
                   (unsigned long long)now, (long)enc[0].count, (long)enc[1].count, adc_raw,
                   (unsigned long)enc[0].edges_a, (unsigned long)enc[0].edges_b, (unsigned long)enc[1].edges_a,
                   (unsigned long)enc[1].edges_b, (unsigned long)enc[0].bad, (unsigned long)enc[1].bad,
                   g[0], g[1], g[2], a[0], a[1], a[2], imu_ok ? 1 : 0, duty_a, duty_b,
                   (unsigned long)imu_int1_edges);
        }
        tof_poll();
    }
}
