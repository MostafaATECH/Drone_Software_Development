#ifndef IMU_H
#define IMU_H

struct IMU_Data {
    float accel_x;
    float accel_y;
    float accel_z;

    float gyro_x;
    float gyro_y;
    float gyro_z;

    float roll;
    float pitch;
    float yaw;
};

int IMU_Init(void);
int IMU_Calibrate(void);
int IMU_Read(struct IMU_Data *data);

#endif
