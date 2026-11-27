/* Sample the IMU in its own thread and integrate gyro rates into angles. */
#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"
#include "Management/Sensor_Data.h"

#include <zephyr/kernel.h>

#include <errno.h>
#include <stdbool.h>

/* Change this value to select the IMU reading frequency. */
#define IMU_SAMPLE_RATE_HZ 50U // I use the suggested 50 Hz rate to follow motion without reading continuously.
#define IMU_SAMPLE_PERIOD_MS (1000U / IMU_SAMPLE_RATE_HZ) // I convert Hz to milliseconds; 50 Hz gives 20 ms, with integer division.

#define IMU_THREAD_STACK_SIZE 1536 // I reserve room for sensor calls and calculations; I still need to measure stack use.
#define IMU_THREAD_PRIORITY 5 // I let IMU sampling run before the main thread's serial reporting at priority 10.

/* Current angles start from zero. */
static float roll_angle;
static float pitch_angle;
static float yaw_angle;

/* Latest complete IMU data. */
static struct IMU_Data latest_imu_data;
static bool imu_data_ready;
static int imu_last_error;
static bool imu_thread_started;

/* Keep readers from copying a partly updated sample. */
K_MUTEX_DEFINE(imu_data_mutex);

K_THREAD_STACK_DEFINE(
    imu_thread_stack,
    IMU_THREAD_STACK_SIZE
);

static struct k_thread imu_thread_data;

// Update the angles based on the gyroscope readings and elapsed time.
static void IMU_UpdateAngles(
    struct IMU_Data *data,
    float elapsed_seconds)
{
    /*
     * Degrees/s multiplied by seconds gives a change in degrees.
     * These angles are relative to startup and can drift over time.
     */
    /* Integrate angular velocity to estimate the angles. */
    roll_angle += data->gyro_x * elapsed_seconds;
    pitch_angle += data->gyro_y * elapsed_seconds;
    yaw_angle += data->gyro_z * elapsed_seconds;
    // angle = previous angle + angular velocity × elapsed time

    data->roll = roll_angle;
    data->pitch = pitch_angle;
    data->yaw = yaw_angle;
}

// Thread function that continuously reads IMU data and updates the angles.
static void IMU_Processing_Thread(
    void *arg1,
    void *arg2,
    void *arg3)
{
    /* Zephyr requires these three arguments, but this thread does not use them. */
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    int64_t previous_sample_ms = 0; // calculates the time used for angle integration.

    /* One cycle: read, calculate, publish, then sleep for the remaining period. */
    while (1) {
        int64_t cycle_start_ms = k_uptime_get(); // controls the 20 ms sampling period.
        struct IMU_Data sample = {0}; // Create an empty sample

        int ret = IMU_Read(&sample);

        if (ret == 0) {
            int64_t current_sample_ms = k_uptime_get();
            float elapsed_seconds = 0.0f;

            /* The first good sample has no previous timestamp, so dt stays zero. */
            if (previous_sample_ms != 0) {
                elapsed_seconds =
                    (current_sample_ms - previous_sample_ms)
                    / 1000.0f;
            }

            previous_sample_ms = current_sample_ms;

            IMU_UpdateAngles(&sample, elapsed_seconds);

            k_mutex_lock(&imu_data_mutex, K_FOREVER);

            /* Publish one complete sample; reports only copy this stored data. */
            latest_imu_data = sample;
            imu_data_ready = true;
            imu_last_error = 0;

            k_mutex_unlock(&imu_data_mutex);
            // Add the sample to the mean data analysis for further processing.
            Mean_Data_Analysis_AddIMU(&sample);
        }
        else {
            /*
             * Reset the time so an error does not
             * produce a large angle jump.
             */
            previous_sample_ms = 0;

            k_mutex_lock(&imu_data_mutex, K_FOREVER);

            imu_last_error = ret;

            k_mutex_unlock(&imu_data_mutex);
        }

        /* Reuse this scheduled sample to check tracker state without a second polling loop. */
        Sensor_Data_PublishIMU(&sample, ret);

        /*
         * Subtract the processing time from the sleep time.
         * This keeps the complete cycle close to 50 Hz.
         */
        int64_t used_time_ms =
            k_uptime_get() - cycle_start_ms;

        if (used_time_ms < IMU_SAMPLE_PERIOD_MS) {
            k_sleep(K_MSEC(
                IMU_SAMPLE_PERIOD_MS - used_time_ms
            ));
        }
        else {
            /* The cycle overran: let another ready thread run instead of spinning. */
            k_yield();
        }
    }
}


// Start the IMU processing thread.
int IMU_Processing_Start(void)
{
    if (imu_thread_started) {
        return -EALREADY;
    }

    roll_angle = 0.0f;
    pitch_angle = 0.0f;
    yaw_angle = 0.0f;

    imu_data_ready = false;
    imu_last_error = 0;

    /* Stack is reserved memory for this thread; priority decides when it runs. */
    k_thread_create(
        &imu_thread_data,
        imu_thread_stack,
        K_THREAD_STACK_SIZEOF(imu_thread_stack),
        IMU_Processing_Thread,
        NULL,
        NULL,
        NULL,
        IMU_THREAD_PRIORITY,
        0,
        K_NO_WAIT
    );

    imu_thread_started = true;

    return 0;
}

// Get the latest complete IMU data. Returns 0 on success, or an error code if no valid data is available.
int IMU_Processing_GetData(struct IMU_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&imu_data_mutex, K_FOREVER);

    bool ready = imu_data_ready;
    int last_error = imu_last_error;

    if (ready) {
        *data = latest_imu_data;
    }

    k_mutex_unlock(&imu_data_mutex);

    /* Do not report the old stored sample as current after a read failure. */
    if (last_error < 0) {
        return last_error;
    }

    if (!ready) {
        return -EAGAIN;
    }

    return 0;
}
