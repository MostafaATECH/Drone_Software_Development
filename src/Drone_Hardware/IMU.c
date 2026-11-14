
#include "Drone_Hardware/IMU.h"

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>

#include <errno.h>
#include <stdbool.h>


// IMU Unit conversion constants
#define RAD_TO_DEG 57.2957795f

// Calibration parameters 250 * 10 ms = 2.5s
#define IMU_CALIBRATION_SAMPLES 250
#define IMU_CALIBRATION_DELAY_MS 10

static const struct device *imu_device;

// Bias values for gyroscope calibration
static float gyro_bias_x;
static float gyro_bias_y;
static float gyro_bias_z;

/* Inicialización del MPU6050 */
int IMU_Init(void)
{
    imu_device = DEVICE_DT_GET(DT_NODELABEL(mpu6050));

    if (!device_is_ready(imu_device)) {
        return -ENODEV;
    }
    /* Start without any gyro correction. */
    gyro_bias_x = 0.0f;
    gyro_bias_y = 0.0f;
    gyro_bias_z = 0.0f;
    return 0;
}


// Calibración del giroscopio
/*
Stationary gyro samples
        ↓
add all X, Y and Z readings
        ↓
divide each sum by 250
        ↓
save the average as bias
*/

int IMU_Calibrate(void)
{
    if (imu_device == NULL || !device_is_ready(imu_device)) {
        return -ENODEV;
    }

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    struct sensor_value gyro[3];

    /* The sensor must stay still while these samples are collected. */
    for (int sample = 0; sample < IMU_CALIBRATION_SAMPLES; sample++) {
        int ret = sensor_sample_fetch(imu_device);

        if (ret < 0) {
            return ret;
        }

        ret = sensor_channel_get(
            imu_device,
            SENSOR_CHAN_GYRO_XYZ,
            gyro
        );

        if (ret < 0) {
            return ret;
        }

        sum_x +=
            (float)sensor_value_to_double(&gyro[0]) * RAD_TO_DEG;

        sum_y +=
            (float)sensor_value_to_double(&gyro[1]) * RAD_TO_DEG;

        sum_z +=
            (float)sensor_value_to_double(&gyro[2]) * RAD_TO_DEG;

        k_sleep(K_MSEC(IMU_CALIBRATION_DELAY_MS));
    }

    /* The average stationary reading is the gyro bias. */
    gyro_bias_x = sum_x / IMU_CALIBRATION_SAMPLES;
    gyro_bias_y = sum_y / IMU_CALIBRATION_SAMPLES;
    gyro_bias_z = sum_z / IMU_CALIBRATION_SAMPLES;

    return 0;
}



/* Lectura de acelerómetro y giroscopio */
int IMU_Read(struct IMU_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    if (imu_device == NULL || !device_is_ready(imu_device)) {
        return -ENODEV;
    }

    struct sensor_value accel[3];
    struct sensor_value gyro[3];

    int ret = sensor_sample_fetch(imu_device);

    if (ret < 0) {
        return ret;
    }

    /* Lectura del acelerómetro */
    ret = sensor_channel_get(
        imu_device,
        SENSOR_CHAN_ACCEL_XYZ,
        accel
    );

    if (ret < 0) {
        return ret;
    }

    /* Lectura del giroscopio */
    ret = sensor_channel_get(
        imu_device,
        SENSOR_CHAN_GYRO_XYZ,
        gyro
    );

    if (ret < 0) {
        return ret;
    }

    /* Aceleración en m/s² */
    data->accel_x = (float)sensor_value_to_double(&accel[0]);
    data->accel_y = (float)sensor_value_to_double(&accel[1]);
    data->accel_z = (float)sensor_value_to_double(&accel[2]);

        /* Convert to degrees/s and remove the stationary offset. */
    data->gyro_x =
        (float)sensor_value_to_double(&gyro[0]) * RAD_TO_DEG
        - gyro_bias_x;

    data->gyro_y =
        (float)sensor_value_to_double(&gyro[1]) * RAD_TO_DEG
        - gyro_bias_y;

    data->gyro_z =
        (float)sensor_value_to_double(&gyro[2]) * RAD_TO_DEG
        - gyro_bias_z;

    return 0;
}
