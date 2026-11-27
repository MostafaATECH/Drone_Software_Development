/* Cache the latest sensor readings for reports, logging, and tracker-state checks. */
#include "Management/Sensor_Data.h"
#include "Management/Drone_Status.h"
#include "Management/Mean_Data_Analysis.h"
#include "Management/Modes_Internal.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <errno.h>
#include <stdbool.h>

#define SLOW_SENSOR_MS 2000
#define IMU_CONFIRM_MAX_AGE_MS 100 /* Allow several 20 ms sample periods before treating motion data as stale. */

static struct Sensor_Data latest_data = {
    .gps_ret = -EAGAIN,
    .position_ret = -EAGAIN,
    .imu_ret = -EAGAIN,
    .ldr_ret = -EAGAIN,
    .th_ret = -EAGAIN,
};
static int64_t next_status_ms = INT64_MAX;
static int64_t last_imu_ms;
static bool status_started;
static atomic_t gps_update_pending;

/* Protect the cached readings and status timing together. Read hardware outside this lock. */
K_MUTEX_DEFINE(sensor_data_mutex);
K_THREAD_STACK_DEFINE(slow_sensor_stack, 1536); // I reserve space for LDR/TH driver calls; I still need to measure stack use.
static struct k_thread slow_sensor_thread;

/* The caller holds sensor_data_mutex. Return true if the state or deadline changed. */
static bool Sensor_Data_UpdateStatusLocked(int64_t now_ms)
{
    if (!status_started) {
        return false;
    }

    int64_t previous_deadline = next_status_ms;
    enum Drone_State previous_state = Drone_Status_Get();
    /* Wait for a fresh sample before confirming motion if the IMU has stalled.
     * Explicit sensor errors still follow the usual PROBLEM confirmation time.
     */
    if (latest_data.imu_ret == 0 && now_ms - last_imu_ms > IMU_CONFIRM_MAX_AGE_MS &&
        (latest_data.gps_ret == 0 || latest_data.gps_ret == -EAGAIN) &&
        latest_data.ldr_ret == 0 && latest_data.th_ret == 0) {
        Drone_Status_ResetMotionConfirmation();
        next_status_ms = INT64_MAX;
    } else {
        next_status_ms = Drone_Status_Update(&latest_data.imu, latest_data.imu_ret,
                                            latest_data.gps_ret, latest_data.ldr_ret,
                                            latest_data.th_ret, now_ms);
    }

    return previous_deadline != next_status_ms || previous_state != Drone_Status_Get();
}

void Sensor_Data_PublishIMU(const struct IMU_Data *sample, int ret)
{
    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    int64_t now_ms = k_uptime_get();
    if (ret == 0) {
        if (latest_data.imu_ret == 0 && now_ms - last_imu_ms > IMU_CONFIRM_MAX_AGE_MS) {
            Drone_Status_ResetMotionConfirmation();
        }
        latest_data.imu = *sample;
        last_imu_ms = now_ms;
    }
    latest_data.imu_ret = ret;
    bool changed = Sensor_Data_UpdateStatusLocked(now_ms);
    k_mutex_unlock(&sensor_data_mutex);

    /* Wake the main loop only when the tracker state or its deadline changes. */
    if (changed) {
        Modes_WakeMain();
    }
}

void Sensor_Data_NotifyGPS(void)
{
    atomic_set(&gps_update_pending, 1);
    Modes_WakeMain();
}

/* Read LDR and TH independently of how often the current mode prints reports. */
static void Slow_Sensor_Thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    /* Read once per period and keep the last successful values if a read fails. */
    while (1) {
        int64_t next_read_ms = k_uptime_get() + SLOW_SENSOR_MS;
        struct LDR_Data ldr = {0};
        struct TH_Data th = {0};

        /* Slow I2C reads must not delay simulator frames or B1 event handling. */
        int ldr_ret = LDR_Read(&ldr);
        int th_ret = TH_Read(&th);

        k_mutex_lock(&sensor_data_mutex, K_FOREVER);
        /* Keep current errors too, so old cached values are not mistaken for new ones. */
        latest_data.ldr_ret = ldr_ret;
        latest_data.th_ret = th_ret;
        if (ldr_ret == 0) {
            latest_data.ldr = ldr;
        }
        if (th_ret == 0) {
            latest_data.th = th;
        }
        bool changed = Sensor_Data_UpdateStatusLocked(k_uptime_get());
        k_mutex_unlock(&sensor_data_mutex);
        if (changed) {
            Modes_WakeMain();
        }

        /* Count each new valid measurement once, not each printed copy. */
        if (ldr_ret == 0) {
            Mean_Data_Analysis_AddLight(&ldr);
        }
        if (th_ret == 0) {
            Mean_Data_Analysis_AddEnvironment(&th);
        }

        k_sleep(K_TIMEOUT_ABS_MS(next_read_ms));
    }
}

void Sensor_Data_Start(void)
{
    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    status_started = true;
    Sensor_Data_UpdateStatusLocked(k_uptime_get());
    k_mutex_unlock(&sensor_data_mutex);

    k_thread_create(&slow_sensor_thread, slow_sensor_stack,
                    K_THREAD_STACK_SIZEOF(slow_sensor_stack),
                    Slow_Sensor_Thread, NULL, NULL, NULL, 5, 0, K_NO_WAIT);
}

void Sensor_Data_GetSnapshot(struct Sensor_Data *data)
{
    if (data == NULL) {
        return;
    }

    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    *data = latest_data;
    k_mutex_unlock(&sensor_data_mutex);
}

void Sensor_Data_RefreshGPS(void)
{
    if (!atomic_cas(&gps_update_pending, 1, 0)) {
        return;
    }

    GPS_Processing_Update();
    struct GPS_ProcessedData gps_processed = {0};
    int position_ret = GPS_Processing_GetData(&gps_processed);

    struct GPS_Data gps = {0};
    int gps_ret = GPS_GetData(&gps);

    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    latest_data.gps = gps;
    latest_data.gps_processed = gps_processed;
    latest_data.position_ret = position_ret;
    latest_data.gps_ret = gps_ret;
    k_mutex_unlock(&sensor_data_mutex);
}

int64_t Sensor_Data_CheckStatus(int64_t now_ms)
{
    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    if (now_ms >= next_status_ms) {
        Sensor_Data_UpdateStatusLocked(now_ms);
    }
    int64_t next_deadline = next_status_ms;
    k_mutex_unlock(&sensor_data_mutex);

    return next_deadline;
}
