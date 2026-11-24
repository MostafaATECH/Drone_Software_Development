
#ifndef DATA_SENDING_H
#define DATA_SENDING_H

#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint16_t sequence;
    uint32_t timestamp;

    uint8_t gps_fix;
    uint8_t satellites;
    double latitude;
    double longitude;
    double altitude;

    double x;
    double y;
    double z;

    double vx;
    double vy;
    double vz;

    float roll;
    float pitch;
    float yaw;

    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    float light;
    float temperature;
    float humidity;

    char state[9];
    uint16_t flags;
} SIMU_Data;

/* Generate and send one SIMU frame */
void Data_Sending_Run(void);

/* Calculate flags for the frame */
uint16_t CalculateFlags(int gps_ret, int imu_ret, int ldr_ret, int th_ret, uint8_t gps_fix);

/* Create the data frame */
int CreateFrame(const SIMU_Data *data, char *frame, size_t frame_size);

#endif /* DATA_SENDING_H */
