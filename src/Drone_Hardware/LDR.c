#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <errno.h>

#include "Drone_Hardware/LDR.h"

#define LDR_NODE DT_PATH(zephyr_user)

static const struct adc_dt_spec ldr_adc =
    ADC_DT_SPEC_GET_BY_NAME(LDR_NODE, ldr);

static int dark_value = -1;
static int bright_value = -1;

int LDR_Init(void)
{
    if (!adc_is_ready_dt(&ldr_adc)) {
        return -ENODEV;
    }

    return adc_channel_setup_dt(&ldr_adc);
}

void LDR_SetCalibration(int dark_raw, int bright_raw)
{
    dark_value = dark_raw;
    bright_value = bright_raw;
}

int LDR_Read(struct LDR_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    int16_t raw_value;

    struct adc_sequence sequence = {
        .buffer = &raw_value,
        .buffer_size = sizeof(raw_value),
    };

    int ret = adc_sequence_init_dt(
        &ldr_adc,
        &sequence
    );

    if (ret < 0) {
        return ret;
    }

    ret = adc_read_dt(&ldr_adc, &sequence);

    if (ret < 0) {
        return ret;
    }

    data->raw = raw_value;

    int32_t millivolts = raw_value;

    ret = adc_raw_to_millivolts_dt(
        &ldr_adc,
        &millivolts
    );

    data->millivolts = (ret == 0) ? millivolts : -1;

    if (dark_value >= 0 &&
        bright_value >= 0 &&
        dark_value != bright_value) {

        float percentage =
            100.0f * (raw_value - dark_value) /
            (float)(bright_value - dark_value);

        if (percentage < 0.0f) {
            percentage = 0.0f;
        }

        if (percentage > 100.0f) {
            percentage = 100.0f;
        }

        data->light_percentage = percentage;
    }
    else {
        data->light_percentage = -1.0f;
    }

    return 0;
}