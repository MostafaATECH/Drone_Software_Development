/* Read temperature and relative humidity using the Si7021 sensor driver. */
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <errno.h>

#include "Drone_Hardware/T_H.h"

#define TH_NODE DT_NODELABEL(si7021) // I select the temperature/humidity sensor declared as si7021 in the overlay.

static const struct device *th_dev =
    DEVICE_DT_GET(TH_NODE);

/* Check driver readiness. A successful measurement is checked separately in TH_Read. */
int TH_Init(void)
{
    if (!device_is_ready(th_dev)) {
        return -ENODEV;
    }

    return 0;
}

/* Fill the caller's structure; return 0 on success or a negative error code. */
int TH_Read(struct TH_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    /* Ask the driver to take a new measurement before getting its channels. */
    int ret = sensor_sample_fetch(th_dev);

    if (ret < 0) {
        return ret;
    }

    /* sensor_value holds a whole-number part and a fractional part. */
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

    /* Store Celsius and percent RH only after both channel reads succeeded. */
    data->temperature =
        sensor_value_to_double(&temperature);

    data->humidity =
        sensor_value_to_double(&humidity);

    return 0;
}
