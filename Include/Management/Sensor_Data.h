#ifndef SENSOR_DATA_H
#define SENSOR_DATA_H

#include "Drone_Hardware/GPS.h"
#include "Management/GPS_Processing.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

/* Both reports and Flash logging use the same readings and error codes. */
struct Sensor_Data {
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

/* Copy the latest readings and their return codes together. */
void Sensor_Data_GetSnapshot(struct Sensor_Data *data);

/* Called by the GPS and IMU threads after receiving a reading. */
void Sensor_Data_NotifyGPS(void);
void Sensor_Data_PublishIMU(const struct IMU_Data *sample, int ret);

#endif
