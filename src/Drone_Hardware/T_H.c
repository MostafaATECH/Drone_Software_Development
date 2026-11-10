#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <errno.h>

#include "Drone_Hardware/T_H.h"

#define TH_NODE DT_NODELABEL(si7021)

static const struct device *th_dev =
    DEVICE_DT_GET(TH_NODE);

int TH_Init(void)
{
    if (!device_is_ready(th_dev)) {
        return -ENODEV;
    }

    return 0;
}

int TH_Read(struct TH_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    int ret = sensor_sample_fetch(th_dev);

    if (ret < 0) {
        return ret;
    }

    struct sensor_value temperature;
    struct sensor_value humidity;

    ret = sensor_channel_get(
        th_dev,
        SENSOR_CHAN_AMBIENT_TEMP,
        &temperature
    );

    if (ret < 0) {
        return ret;
    }

    ret = sensor_channel_get(
        th_dev,
        SENSOR_CHAN_HUMIDITY,
        &humidity
    );

    if (ret < 0) {
        return ret;
    }

    data->temperature =
        sensor_value_to_double(&temperature);

    data->humidity =
        sensor_value_to_double(&humidity);

    return 0;
}