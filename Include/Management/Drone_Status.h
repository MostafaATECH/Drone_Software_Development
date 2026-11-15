#ifndef DRONE_STATUS_H
#define DRONE_STATUS_H

#include <stdint.h>

#include "Drone_Hardware/IMU.h"

/* The project requires exactly these three tracker states. */
enum Drone_State {
    DRONE_IDLE,
    DRONE_FLYING,
    DRONE_PROBLEM
};

/* Start the status logic in IDLE. */
void Drone_Status_Init(void);

/* Update the status using readings already collected by the application. */
void Drone_Status_Update(
    const struct IMU_Data *imu,
    int imu_ret,
    int gps_ret,
    int ldr_ret,
    int th_ret,
    int64_t now_ms
);

/* Get the current state as an enum or readable text. */
enum Drone_State Drone_Status_Get(void);
const char *Drone_Status_GetName(void);

#endif
