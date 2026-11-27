#ifndef MODES_INTERNAL_H
#define MODES_INTERNAL_H

#include <stdint.h>

/* Signal the main loop after a button event, GPS update, or status change. */
void Modes_WakeMain(void);

/* Called by Modes during startup and each wake-up. */
void Sensor_Data_Start(void);
void Sensor_Data_RefreshGPS(void);

/* Check any due status transition and return its next deadline, or INT64_MAX. */
int64_t Sensor_Data_CheckStatus(int64_t now_ms);

#endif
