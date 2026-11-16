
/* Convert global GPS fixes into local position and estimated velocity. */
#include "Management/GPS_Processing.h"
#include "Drone_Hardware/GPS.h"

#include <zephyr/kernel.h>

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Mean Earth radius used for the local latitude/longitude conversion. */
#define GPS_EARTH_RADIUS_M 6371000.0 // I approximate Earth as a sphere to convert nearby GPS coordinate changes into metres.
#define GPS_DEGREES_TO_RADIANS 0.017453292519943295 // I use pi/180 because the trigonometric functions expect radians.

static bool gps_origin_set;
static bool gps_processing_initialized;
static uint32_t last_update_id;
static int64_t last_sample_time_ms;

static double origin_latitude_rad;
static double origin_longitude_rad;
static double origin_cos_latitude;

static float previous_x;
static float previous_y;
static float previous_z;
static float origin_altitude;

static struct GPS_ProcessedData latest_gps_data;

/* Protects the processed GPS values shared with the telemetry thread. */
K_MUTEX_DEFINE(gps_processing_mutex);

/* Reset the reference position once at startup, not on each mode change. */
int GPS_Processing_Init(void)
{
    k_mutex_lock(&gps_processing_mutex, K_FOREVER);

    gps_origin_set = false;
    gps_processing_initialized = true;
    last_update_id = 0;
    last_sample_time_ms = 0;

    origin_latitude_rad = 0.0;
    origin_longitude_rad = 0.0;
    origin_cos_latitude = 1.0;

    previous_x = 0.0f;
    previous_y = 0.0f;
    previous_z = 0.0f;
    origin_altitude = 0.0f;

    latest_gps_data = (struct GPS_ProcessedData){0};

    k_mutex_unlock(&gps_processing_mutex);

    return 0;
}

/* Called often by Modes; only a new valid GGA sentence changes the result. */
int GPS_Processing_Update(void)
{
    if (!gps_processing_initialized) {
        return -EACCES;
    }

    struct GPS_Data gps = {0};
    int ret = GPS_GetData(&gps);

    if (ret < 0 || !gps.valid || !gps.fix) {
        /* Keep the origin, but do not present old values as a valid fix. */
        k_mutex_lock(&gps_processing_mutex, K_FOREVER);
        latest_gps_data.valid = false;
        last_sample_time_ms = 0;
        k_mutex_unlock(&gps_processing_mutex);
        return ret < 0 ? ret : -ENODATA;
    }

    k_mutex_lock(&gps_processing_mutex, K_FOREVER);

    /* Ignore repeated reads of the same GGA sentence. */
    if (gps.update_id == last_update_id) {
        k_mutex_unlock(&gps_processing_mutex);
        return -EALREADY;
    }

    last_update_id = gps.update_id;

    /* The trigonometric calculations below use radians, not degrees. */
    double latitude_rad =
        gps.latitude * GPS_DEGREES_TO_RADIANS;

    double longitude_rad =
        gps.longitude * GPS_DEGREES_TO_RADIANS;

    /* The first valid GPS position becomes the local origin. */
    if (!gps_origin_set) {

        origin_latitude_rad = latitude_rad;
        origin_longitude_rad = longitude_rad;
        /* Longitude distances get smaller as we move away from the equator. */
        origin_cos_latitude = cos(origin_latitude_rad);

        previous_x = 0.0f;
        previous_y = 0.0f;
        previous_z = 0.0f;

        origin_altitude = gps.altitude;

        last_sample_time_ms = k_uptime_get();
        gps_origin_set = true;

        latest_gps_data.x = 0.0f;
        latest_gps_data.y = 0.0f;
        latest_gps_data.z = 0.0f;

        latest_gps_data.vx = 0.0f;
        latest_gps_data.vy = 0.0f;
        latest_gps_data.vz = 0.0f;

        latest_gps_data.valid = true;

        k_mutex_unlock(&gps_processing_mutex);

        return 0;
    }

    /* Local approximation near the origin: X East, Y North, Z Up, all in metres. */
    /* Convert longitude displacement into East position (X). */
    float x = (float)(
        GPS_EARTH_RADIUS_M *
        origin_cos_latitude *
        (longitude_rad - origin_longitude_rad)
    );

    /* Convert latitude displacement into North position (Y). */
    float y = (float)(
        GPS_EARTH_RADIUS_M *
        (latitude_rad - origin_latitude_rad)
    );

    /* Calculate altitude relative to the initial GPS altitude. */
    float z = gps.altitude - origin_altitude;

    int64_t current_sample_time_ms = k_uptime_get();

    int64_t elapsed_time_ms =
        current_sample_time_ms - last_sample_time_ms;

    /* Calculate velocity using the difference between GPS positions. */
    /* The first sample after a fix loss only restarts the velocity timing. */
    if (last_sample_time_ms != 0 && elapsed_time_ms > 0) {

        /* Velocity = change in position / seconds between processed fixes. */
        float elapsed_seconds =
            (float)elapsed_time_ms / 1000.0f;

        latest_gps_data.vx =
            (x - previous_x) / elapsed_seconds;

        latest_gps_data.vy =
            (y - previous_y) / elapsed_seconds;

        latest_gps_data.vz =
            (z - previous_z) / elapsed_seconds;
    }
    else {
        latest_gps_data.vx = 0.0f;
        latest_gps_data.vy = 0.0f;
        latest_gps_data.vz = 0.0f;
    }

    latest_gps_data.x = x;
    latest_gps_data.y = y;
    latest_gps_data.z = z;

    latest_gps_data.valid = true;

    /* Save this position and time for the next new fix. */
    previous_x = x;
    previous_y = y;
    previous_z = z;

    last_sample_time_ms = current_sample_time_ms;

    k_mutex_unlock(&gps_processing_mutex);

    return 0;
}

/* Copy the latest result under the lock; -EAGAIN means it is not valid yet. */
int GPS_Processing_GetData(struct GPS_ProcessedData *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    if (!gps_processing_initialized) {
        return -EACCES;
    }

    k_mutex_lock(&gps_processing_mutex, K_FOREVER);

    *data = latest_gps_data;

    bool valid = latest_gps_data.valid;

    k_mutex_unlock(&gps_processing_mutex);

    if (!valid) {
        return -EAGAIN;
    }

    return 0;
}
