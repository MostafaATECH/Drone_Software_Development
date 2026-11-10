
#include "Drone_Hardware/IMU.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>

#include <errno.h>

#define RAD_TO_DEG 57.2957795f

static const struct device *imu_device;

/* Inicialización del MPU6050 */
int IMU_Init(void)
{
    imu_device = DEVICE_DT_GET(DT_NODELABEL(mpu6050));

    if (!device_is_ready(imu_device)) {
        return -ENODEV;
    }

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

    /* Velocidad angular en grados/s */
    data->gyro_x =
        (float)sensor_value_to_double(&gyro[0]) * RAD_TO_DEG;

    data->gyro_y =
        (float)sensor_value_to_double(&gyro[1]) * RAD_TO_DEG;

    data->gyro_z =
        (float)sensor_value_to_double(&gyro[2]) * RAD_TO_DEG;

    return 0;
}
