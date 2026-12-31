#pragma once
#include <stdint.h>

#include "config.h"

typedef enum { TOF_ABSENT = 0, TOF_OK, TOF_FAIL } tof_state_t;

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
uint32_t tof_i2c_hz(void);
