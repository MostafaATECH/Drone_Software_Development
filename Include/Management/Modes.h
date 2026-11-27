#ifndef MODES_H
#define MODES_H

#include <stdint.h>

enum Operating_Mode {
    MODE_TEST,
    MODE_NORMAL,
    MODE_SIMU,
    MODE_ADVANCED
};

/* Call once, after the sensors and RGB outputs have been initialized. */
int Modes_Init(void);
enum Operating_Mode Modes_Get(void);

/* Run one application cycle and return the next wake-up time in ms. */
int64_t Modes_Run(void);
void Modes_WaitForWork(int64_t wake_ms);

#endif
