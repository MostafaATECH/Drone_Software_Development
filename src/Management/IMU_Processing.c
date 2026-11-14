#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"

#include <zephyr/kernel.h>

#include <errno.h>
#include <stdbool.h>

/* Change this value to select the IMU reading frequency. */
#define IMU_SAMPLE_RATE_HZ 50U
#define IMU_SAMPLE_PERIOD_MS (1000U / IMU_SAMPLE_RATE_HZ)

#define IMU_THREAD_STACK_SIZE 1536
#define IMU_THREAD_PRIORITY 5

/* Current angles start from zero. */
static float roll_angle;
static float pitch_angle;
static float yaw_angle;

/* Latest complete IMU data. */
static struct IMU_Data latest_imu_data;
static bool imu_data_ready;
static int imu_last_error;
static bool imu_thread_started;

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
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    int64_t previous_sample_ms = 0;

    while (1) {
        int64_t cycle_start_ms = k_uptime_get();
        struct IMU_Data sample = {0};

        int ret = IMU_Read(&sample);

        if (ret == 0) {
            int64_t current_sample_ms = k_uptime_get();
            float elapsed_seconds = 0.0f;

            if (previous_sample_ms != 0) {
                elapsed_seconds =
                    (current_sample_ms - previous_sample_ms)
                    / 1000.0f;
            }

            previous_sample_ms = current_sample_ms;

            IMU_UpdateAngles(&sample, elapsed_seconds);

            k_mutex_lock(&imu_data_mutex, K_FOREVER);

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

    if (last_error < 0) {
        return last_error;
    }

    if (!ready) {
        return -EAGAIN;
    }

    return 0;
}
