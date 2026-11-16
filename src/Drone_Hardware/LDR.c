/* Read the light sensor voltage through the ADC configured in the overlay. */
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <errno.h>

#include "Drone_Hardware/LDR.h"

/* A 12-bit ADC represents voltage using counts from 0 to 4095. */
#define ADC_MAX_VALUE 4095.0f // I use 4095 as the full-scale count for a 12-bit ADC; the calibrated formula uses measured endpoints.
#define LDR_NODE DT_PATH(zephyr_user) // I get the LDR ADC connection from the zephyr,user node in the overlay.

static const struct adc_dt_spec ldr_adc =
    ADC_DT_SPEC_GET_BY_NAME(LDR_NODE, ldr);

/* I use the average raw readings from the covered and phone-light tests. */
static int dark_value = 3870; // I use the average covered reading as my 0% light reference.
static int bright_value = 1393; // I use the average phone-light reading as my 100% reference, not as a lux measurement.

/* Check the ADC and configure its channel once during startup. */
int LDR_Init(void)
{
    if (!adc_is_ready_dt(&ldr_adc))
    {
        return -ENODEV;
    }

    return adc_channel_setup_dt(&ldr_adc);
}

/* Store measured endpoints. The current percentage formula does not use them yet. */
/* LDR_Read now uses these saved endpoints to calculate the percentage. */
void LDR_SetCalibration(int dark_raw, int bright_raw)
{
    dark_value = dark_raw;
    bright_value = bright_raw;
}

/* Return the raw ADC count, voltage in mV, and the current light percentage. */
int LDR_Read(struct LDR_Data *data)
{
    if (data == NULL)
    {
        return -EINVAL;
    }

    /* Equal endpoints would cause a division by zero. */
    if (dark_value == bright_value)
    {
        return -EINVAL;
    }

    int16_t raw_value;

    /* Tell the ADC where to put this single conversion result. */
    struct adc_sequence sequence = {
        .buffer = &raw_value,
        .buffer_size = sizeof(raw_value),
    };

    int ret = adc_sequence_init_dt(
        &ldr_adc,
        &sequence);

    if (ret < 0)
    {
        return ret;
    }

    ret = adc_read_dt(&ldr_adc, &sequence);

    if (ret < 0)
    {
        return ret;
    }

    data->raw = raw_value;

    /* Voltage conversion changes this variable, so keep the raw count separately. */
    int32_t millivolts = raw_value;

    ret = adc_raw_to_millivolts_dt(
        &ldr_adc,
        &millivolts);

    data->millivolts = (ret == 0) ? millivolts : -1;

    /*
     * This assumes brighter light gives a lower ADC count with our wiring.
     * It maps the full ADC range, not the measured dark/bright endpoints yet.
     */
    /* I now use the measured endpoints instead of the full ADC range above. */
    float percentage =
        (((float)dark_value - (float)raw_value) /
         ((float)dark_value - (float)bright_value)) * 100.0f;

    /* Keep the reported result inside the 0-100 percent range. */
    if (percentage < 0.0f)
    {
        percentage = 0.0f;
    }

    if (percentage > 100.0f)
    {
        percentage = 100.0f;
    }

    data->light_percentage = percentage;
    return 0;
}
