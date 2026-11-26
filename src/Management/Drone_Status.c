/* Decide the tracker state from readings, errors and confirmation times. */
#include "Management/Drone_Status.h"

#include <zephyr/sys/atomic.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <errno.h>

/* These limits are starting values and can be adjusted after testing. */
#define GRAVITY_MS2             9.80665f // I compare acceleration magnitude with gravity because it is not zero at rest.
#define MOVEMENT_ACCEL_MS2      1.5f // I use this starting margin around gravity to reduce noise-triggered movement; it still needs testing.
#define MOVEMENT_GYRO_DPS       5.0f // I use 5 degrees/s as a starting rotation threshold, above small stationary gyro readings.

/* A condition must continue for this long before the state changes. */
#define PROBLEM_CONFIRM_MS      2000 // I require two seconds of a detected problem so one brief error does not change the state.
#define FLYING_CONFIRM_MS       1000 // I require one continuous second of movement to avoid reacting to a short bump.
#define IDLE_CONFIRM_MS         3000 // I wait three seconds without detected movement before returning to IDLE.
#define RECOVERY_CONFIRM_MS     2000 // I require at least two seconds of acceptable readings to leave PROBLEM; IDLE still needs three.

/* Static values remember the decision and its timer between function calls. */
/* Sensor threads publish the confirmed state while the main thread reads it. */
static atomic_t current_state;
static enum Drone_State pending_state;
static int64_t pending_since_ms;

/* Start in IDLE with no pending transition. Call once at startup. */
void Drone_Status_Init(void)
{
    atomic_set(&current_state, DRONE_IDLE);
    pending_state = DRONE_IDLE;
    pending_since_ms = 0;
}

/*
 * ret values are sensor return codes: 0 means success, negative means an error.
 * now_ms is system uptime, not GPS UTC time. This function does not read hardware.
 */
int64_t Drone_Status_Update(
    const struct IMU_Data *imu,
    int imu_ret,
    int gps_ret,
    int ldr_ret,
    int th_ret,
    int64_t now_ms)
{
    enum Drone_State requested_state;

    /* A brief read error will not change the state immediately. */
    bool sensor_problem =
        imu_ret != 0 ||
        imu == NULL ||
        /* Waiting for GPS data is not evidence of a hardware failure. */
        (gps_ret != 0 && gps_ret != -EAGAIN) ||
        ldr_ret != 0 ||
        th_ret != 0;

    /* Reject invalid IMU numbers before using them in calculations. */
    /* isfinite rejects NaN and infinity, which cannot be used as valid readings. */
    if (!sensor_problem) {
        if (!isfinite(imu->accel_x) ||
            !isfinite(imu->accel_y) ||
            !isfinite(imu->accel_z) ||
            !isfinite(imu->gyro_x) ||
            !isfinite(imu->gyro_y) ||
            !isfinite(imu->gyro_z)) {
            sensor_problem = true;
        }
    }

    /* PROBLEM is checked first because it has the highest priority. */
    if (sensor_problem) {
        requested_state = DRONE_PROBLEM;
    }
    else {
        /* Magnitude combines the three axes without depending on their signs. */
        float acceleration = sqrtf(
            imu->accel_x * imu->accel_x +
            imu->accel_y * imu->accel_y +
            imu->accel_z * imu->accel_z
        );

        float rotation = sqrtf(
            imu->gyro_x * imu->gyro_x +
            imu->gyro_y * imu->gyro_y +
            imu->gyro_z * imu->gyro_z
        );

        /*
         * At rest, acceleration magnitude stays close to gravity, not zero.
         * This is a motion-based flight estimate, not proof of actual flight.
         */
        /* At rest, acceleration magnitude stays close to gravity. */
        bool moving =
            fabsf(acceleration - GRAVITY_MS2) > MOVEMENT_ACCEL_MS2 ||
            rotation > MOVEMENT_GYRO_DPS;

        requested_state = moving ? DRONE_FLYING : DRONE_IDLE;
    }

    /* Start a new confirmation timer when the condition changes. */
    if (requested_state != pending_state) {
        pending_state = requested_state;
        pending_since_ms = now_ms;
    }

    enum Drone_State confirmed_state = Drone_Status_Get();
    /* The main thread needs a wakeup only while confirmation is pending. */
    if (requested_state == confirmed_state) {
        return INT64_MAX;
    }

    int confirmation_ms;

    if (requested_state == DRONE_PROBLEM) {
        confirmation_ms = PROBLEM_CONFIRM_MS;
    }
    else if (requested_state == DRONE_FLYING) {
        confirmation_ms = FLYING_CONFIRM_MS;
    }
    else {
        confirmation_ms = IDLE_CONFIRM_MS;
    }

    /* Require stable valid readings before leaving PROBLEM. */
    if (confirmed_state == DRONE_PROBLEM &&
        confirmation_ms < RECOVERY_CONFIRM_MS) {
        confirmation_ms = RECOVERY_CONFIRM_MS;
    }

    /* This time check does not block the application. */
    int64_t deadline_ms = pending_since_ms + confirmation_ms;
    if (now_ms >= deadline_ms) {
        atomic_set(&current_state, requested_state);
        return INT64_MAX;
    }
    return deadline_ms;
}

void Drone_Status_ResetMotionConfirmation(void)
{
    if (pending_state != DRONE_PROBLEM) {
        pending_state = Drone_Status_Get();
    }
}

/* The mode loop and reports use this enum to select a colour or state field. */
enum Drone_State Drone_Status_Get(void)
{
    return (enum Drone_State)atomic_get(&current_state);
}

/* Convert the state to readable text for TEST/NORMAL reports. */
const char *Drone_Status_GetName(void)
{
    switch (Drone_Status_Get()) {
    case DRONE_FLYING:
        return "FLYING";

    case DRONE_PROBLEM:
        return "PROBLEM";

    default:
        return "IDLE";
    }
}
