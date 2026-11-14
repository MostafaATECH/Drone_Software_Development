#include "Management/Mean_Data_Analysis.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include <math.h>
#include <stdint.h>

/* The project requires statistics every 30 seconds. */
#define ANALYSIS_WINDOW_SECONDS 30
#define ANALYSIS_WINDOW_MS (ANALYSIS_WINDOW_SECONDS * 1000LL)

/* Statistics for one measured value. */
struct Value_Statistics {
    float sum;
    float minimum;
    float maximum;
    uint32_t sample_count;
};

/* Statistics requested by the project. */
static struct Value_Statistics light_statistics;
static struct Value_Statistics temperature_statistics;
static struct Value_Statistics humidity_statistics;
static struct Value_Statistics acceleration_statistics;
static struct Value_Statistics angular_velocity_statistics;

/* Starting time of the current analysis window. */
static int64_t analysis_start_ms;

/* The IMU and serial threads share these values. */
K_MUTEX_DEFINE(mean_data_mutex);

/* Clear one statistics structure. */
static void Mean_Data_ResetValue(struct Value_Statistics *statistics)
{
    statistics->sum = 0.0f;
    statistics->minimum = 0.0f;
    statistics->maximum = 0.0f;
    statistics->sample_count = 0;
}

/* Clear all measurements before starting a new window. */
static void Mean_Data_ResetAll(void)
{
    Mean_Data_ResetValue(&light_statistics);
    Mean_Data_ResetValue(&temperature_statistics);
    Mean_Data_ResetValue(&humidity_statistics);
    Mean_Data_ResetValue(&acceleration_statistics);
    Mean_Data_ResetValue(&angular_velocity_statistics);
}

/* Add one value to its sum, minimum and maximum. */
static void Mean_Data_AddValue(
    struct Value_Statistics *statistics,
    float value)
{
    /*
     * The first value becomes both the initial
     * minimum and maximum.
     */
    if (statistics->sample_count == 0) {
        statistics->minimum = value;
        statistics->maximum = value;
    }
    else {
        if (value < statistics->minimum) {
            statistics->minimum = value;
        }

        if (value > statistics->maximum) {
            statistics->maximum = value;
        }
    }

    statistics->sum += value;
    statistics->sample_count++;
}

/* Print one completed statistics result. */
static void Mean_Data_PrintValue(
    const char *name,
    const char *unit,
    const struct Value_Statistics *statistics)
{
    if (statistics->sample_count == 0) {
        printk("%s: no valid samples\n", name);
        return;
    }

    float mean =
        statistics->sum / (float)statistics->sample_count;

    printk(
        "%s: mean %.2f %s | min %.2f | max %.2f | samples %u\n",
        name,
        (double)mean,
        unit,
        (double)statistics->minimum,
        (double)statistics->maximum,
        (unsigned int)statistics->sample_count
    );
}

void Mean_Data_Analysis_Init(void)
{
    k_mutex_lock(&mean_data_mutex, K_FOREVER);

    Mean_Data_ResetAll();
    analysis_start_ms = k_uptime_get();

    k_mutex_unlock(&mean_data_mutex);
}

void Mean_Data_Analysis_AddIMU(const struct IMU_Data *imu)
{
    if (imu == NULL) {
        return;
    }

    /*
     * Calculate one combined value from the
     * three acceleration axes.
     */
    float acceleration_magnitude = sqrtf(
        imu->accel_x * imu->accel_x +
        imu->accel_y * imu->accel_y +
        imu->accel_z * imu->accel_z
    );

    /*
     * Calculate one combined value from the
     * three gyroscope axes.
     */
    float angular_velocity_magnitude = sqrtf(
        imu->gyro_x * imu->gyro_x +
        imu->gyro_y * imu->gyro_y +
        imu->gyro_z * imu->gyro_z
    );

    k_mutex_lock(&mean_data_mutex, K_FOREVER);

    Mean_Data_AddValue(
        &acceleration_statistics,
        acceleration_magnitude
    );

    Mean_Data_AddValue(
        &angular_velocity_statistics,
        angular_velocity_magnitude
    );

    k_mutex_unlock(&mean_data_mutex);
}

void Mean_Data_Analysis_AddLight(const struct LDR_Data *ldr)
{
    if (ldr == NULL) {
        return;
    }

    /* Light must be between 0 and 100 percent. */
    if (ldr->light_percentage < 0.0f ||
        ldr->light_percentage > 100.0f) {
        return;
    }

    k_mutex_lock(&mean_data_mutex, K_FOREVER);

    Mean_Data_AddValue(
        &light_statistics,
        ldr->light_percentage
    );

    k_mutex_unlock(&mean_data_mutex);
}

void Mean_Data_Analysis_AddEnvironment(
    const struct TH_Data *environment)
{
    if (environment == NULL) {
        return;
    }

    k_mutex_lock(&mean_data_mutex, K_FOREVER);

    Mean_Data_AddValue(
        &temperature_statistics,
        environment->temperature
    );

    Mean_Data_AddValue(
        &humidity_statistics,
        environment->humidity
    );

    k_mutex_unlock(&mean_data_mutex);
}

void Mean_Data_Analysis_PrintIfReady(void)
{
    struct Value_Statistics light_result;
    struct Value_Statistics temperature_result;
    struct Value_Statistics humidity_result;
    struct Value_Statistics acceleration_result;
    struct Value_Statistics angular_velocity_result;

    int64_t current_time_ms = k_uptime_get();

    k_mutex_lock(&mean_data_mutex, K_FOREVER);

    if ((current_time_ms - analysis_start_ms) <
        ANALYSIS_WINDOW_MS) {
        k_mutex_unlock(&mean_data_mutex);
        return;
    }

    /*
     * Copy the finished results before starting
     * the next 30-second window.
     */
    light_result = light_statistics;
    temperature_result = temperature_statistics;
    humidity_result = humidity_statistics;
    acceleration_result = acceleration_statistics;
    angular_velocity_result = angular_velocity_statistics;

    Mean_Data_ResetAll();
    analysis_start_ms = current_time_ms;

    k_mutex_unlock(&mean_data_mutex);

    /*
     * Printing happens after unlocking the mutex
     * so the IMU thread is not blocked by printk.
     */
    printk("\n");
    printk("====================================\n");
    printk("       30-SECOND DATA ANALYSIS\n");
    printk("====================================\n");

    Mean_Data_PrintValue(
        "Light",
        "%",
        &light_result
    );

    Mean_Data_PrintValue(
        "Temperature",
        "C",
        &temperature_result
    );

    Mean_Data_PrintValue(
        "Relative humidity",
        "%",
        &humidity_result
    );

    Mean_Data_PrintValue(
        "Acceleration magnitude",
        "m/s2",
        &acceleration_result
    );

    Mean_Data_PrintValue(
        "Angular velocity magnitude",
        "deg/s",
        &angular_velocity_result
    );

    printk("====================================\n");
}