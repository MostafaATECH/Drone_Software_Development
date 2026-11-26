#ifndef MODES_H
#define MODES_H

#include <stdint.h>
#include "Drone_Hardware/GPS.h"
#include "Management/GPS_Processing.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

enum Operating_Mode {
    MODE_TEST,
    MODE_NORMAL,
    MODE_SIMU,
    MODE_ADVANCED
};

/* Both reports use the same readings and their latest error codes. */
struct Modes_Data {
    struct GPS_Data gps;
    struct GPS_ProcessedData gps_processed;
    struct IMU_Data imu;
    struct LDR_Data ldr;
    struct TH_Data th;
    int gps_ret;
    int position_ret;
    int imu_ret;
    int ldr_ret;
    int th_ret;
};

/* Call once, after the sensors and RGB outputs have been initialized. */
int Modes_Init(void);
enum Operating_Mode Modes_Get(void);
void Modes_GetData(struct Modes_Data *data);

/* Run one application cycle and return the next wake-up time in ms. */
int64_t Modes_Run(void);
void Modes_WaitForWork(int64_t wake_ms);

/* Called from the sensor threads after publishing new data. */
void Modes_NotifyGPS(void);
void Modes_PublishIMU(const struct IMU_Data *sample, int ret);

#endif
