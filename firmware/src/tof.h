#pragma once
#include <stdint.h>

#include "config.h"

typedef enum { TOF_ABSENT = 0, TOF_OK, TOF_FAIL, TOF_OFF } tof_state_t;

typedef struct {
    tof_state_t state;
    uint8_t addr7;       // I2C address in use (7-bit)
    const char *msg;     // short reason when not OK
    uint32_t frames;
    uint32_t errors;
} tof_info_t;

// Assigns addresses, uploads firmware, starts ranging on every sensor that answers.
// Prints progress as "I ..." lines. Returns the number of sensors ranging.
int tof_init_all(void);
// Services one sensor (round-robin): if it has a new frame, prints an "F" line.
void tof_poll(void);
void tof_stop_all(void);
// Bench wiring test: prints "I diag ..." lines. Leaves all LPN low; re-run tof_init_all() after.
void tof_diag(void);
const tof_info_t *tof_info(int i);
// Bit i = S(i+1) in use. A disabled sensor is never initialised: its LPN stays low (off the bus).
// Takes effect at the next tof_init_all().
void tof_set_mask(uint8_t mask);
uint8_t tof_mask(void);
const char *tof_state_name(tof_state_t s);
uint32_t tof_i2c_hz(void);
