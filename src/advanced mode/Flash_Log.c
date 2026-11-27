/* Power-fail-safe telemetry ring stored in the reserved internal-flash NVS area. */
#include "advanced mode/Flash_Log.h"

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

#define LOG_ID_BASE 1U
#define LOG_INTERVAL_SECONDS 30U //Store every 30 sec so we dont have to wait in class
#define LOG_RETRY_MS 20 /* Keep the old retry spacing after a failed flash write. */

struct Telemetry_Record {
    uint32_t sequence;
    uint32_t uptime_seconds;
    uint8_t utc_valid;
    uint8_t utc_hours;
    uint8_t utc_minutes;
    uint8_t utc_seconds;
    uint8_t gps_fix;
    uint8_t satellites;
    uint8_t state;
    uint16_t validity;
    float latitude;
    float longitude;
    float altitude;
    float x, y, z;
    float roll, pitch, yaw;
    float accel_magnitude;
    float gyro_magnitude;
    float light;
    float temperature;
    float humidity;
};

static struct nvs_fs log_fs;
static uint32_t next_sequence;
static uint32_t last_record_uptime;
static int64_t next_retry_ms;
static bool log_ready;

/* Map a record sequence to one of the fixed NVS IDs used by the ring. */
static uint16_t SlotId(uint32_t sequence)
{
    return (uint16_t)(LOG_ID_BASE + sequence % FLASH_LOG_CAPACITY);
}

/* Read a ring slot and reject it if it belongs to an older sequence. */
static int ReadBySequence(uint32_t sequence, struct Telemetry_Record *record)
{
    ssize_t length = nvs_read(&log_fs, SlotId(sequence), record, sizeof(*record));
    if (length != sizeof(*record) || record->sequence != sequence) {
        return -ENOENT;
    }
    return 0;
}

/* Mount the reserved NVS partition and recover the next sequence after reboot. */
int Flash_Log_Init(void)
{
    const struct flash_area *area;
    int ret = flash_area_open(PARTITION_ID(storage_partition), &area);
    if (ret != 0) {
        return ret;
    }

    const struct device *flash = flash_area_get_device(area);
    struct flash_pages_info page_info;
    ret = flash_get_page_info_by_offs(flash, area->fa_off, &page_info);
    if (ret != 0) {
        flash_area_close(area);
        return ret;
    }

    log_fs.flash_device = flash;
    log_fs.offset = area->fa_off;
    log_fs.sector_size = page_info.size;
    log_fs.sector_count = area->fa_size / page_info.size;
    ret = nvs_mount(&log_fs);
    flash_area_close(area);
    if (ret != 0) {
        return ret;
    }

    /* Recover the next sequence from existing ring slots after reset. */
    uint32_t newest = 0;
    bool found = false;
    for (uint8_t slot = 0; slot < FLASH_LOG_CAPACITY; slot++) {
        struct Telemetry_Record record;
        ssize_t length = nvs_read(&log_fs, (uint16_t)(LOG_ID_BASE + slot),
                                  &record, sizeof(record));
        if (length != sizeof(record)) {
            continue;
        }
        if (!found || (int32_t)(record.sequence - newest) > 0) {
            newest = record.sequence;
            found = true;
        }
    }
    next_sequence = found ? newest + 1U : 0U;
    last_record_uptime = 0U;
    next_retry_ms = 0;
    log_ready = true;
    return 0;
}

int64_t Flash_Log_NextDeadline(int64_t now_ms)
{
    if (!log_ready) {
        return INT64_MAX;
    }

    /* Derive the wakeup from the same whole-second timestamps stored in flash. */
    uint32_t elapsed_seconds = (uint32_t)(now_ms / 1000) - last_record_uptime;
    if (next_sequence == 0U || elapsed_seconds >= LOG_INTERVAL_SECONDS) {
        return MAX(now_ms, next_retry_ms);
    }
    return now_ms - now_ms % 1000 + (LOG_INTERVAL_SECONDS - elapsed_seconds) * 1000;
}

/* Build and persist one NORMAL-mode snapshot when the logging interval expires. */
void Flash_Log_Record(const struct Sensor_Data *data, enum Drone_State state,
                      int64_t now_ms)
{
    if (data == NULL || now_ms < Flash_Log_NextDeadline(now_ms)) {
        return;
    }

    struct Telemetry_Record record = {0};
    record.sequence = next_sequence;
    record.uptime_seconds = (uint32_t)(now_ms / 1000);
    record.state = (uint8_t)state;
    record.gps_fix = data->gps_ret == 0 && data->gps.fix;
    record.satellites = data->gps_ret == 0 ? (uint8_t)data->gps.satellites : 0U;
    record.utc_valid = data->gps_ret == 0 && data->gps.valid;
    if (record.utc_valid) {
        record.utc_hours = (uint8_t)data->gps.hours;
        record.utc_minutes = (uint8_t)data->gps.minutes;
        record.utc_seconds = (uint8_t)data->gps.seconds;
    }
    if (data->gps_ret == 0) {
        record.latitude = data->gps.latitude;
        record.longitude = data->gps.longitude;
        record.altitude = data->gps.altitude;
    } else {
        record.validity |= 0x0002;
    }
    if (data->position_ret == 0 && record.gps_fix) {
        record.x = data->gps_processed.x;
        record.y = data->gps_processed.y;
        record.z = data->gps_processed.z;
    } else {
        record.validity |= 0x0010;
    }
    if (data->imu_ret == 0) {
        record.roll = data->imu.roll;
        record.pitch = data->imu.pitch;
        record.yaw = data->imu.yaw;
        record.accel_magnitude = sqrtf(data->imu.accel_x * data->imu.accel_x +
                                       data->imu.accel_y * data->imu.accel_y +
                                       data->imu.accel_z * data->imu.accel_z);
        record.gyro_magnitude = sqrtf(data->imu.gyro_x * data->imu.gyro_x +
                                      data->imu.gyro_y * data->imu.gyro_y +
                                      data->imu.gyro_z * data->imu.gyro_z);
    } else {
        record.validity |= 0x0001;
    }
    if (data->ldr_ret == 0 && data->ldr.light_percentage >= 0.0f) {
        record.light = data->ldr.light_percentage;
    } else {
        record.validity |= 0x0004;
    }
    if (data->th_ret == 0) {
        record.temperature = data->th.temperature;
        record.humidity = data->th.humidity;
    } else {
        record.validity |= 0x0008;
    }

    int ret = nvs_write(&log_fs, SlotId(record.sequence), &record, sizeof(record));
    if (ret < 0) {
        printk("Flash log write failed: %d\n", ret);
        next_retry_ms = k_uptime_get() + LOG_RETRY_MS;
        return;
    }
    next_sequence++;
    last_record_uptime = record.uptime_seconds;
}

/* Count valid entries in the active sequence window, excluding deleted slots. */
uint8_t Flash_Log_Count(void)
{
    if (!log_ready) {
        return 0U;
    }

    uint8_t count = 0U;
    for (uint32_t age = 0U; age < FLASH_LOG_CAPACITY; age++) {
        uint32_t sequence = next_sequence - 1U - age;
        struct Telemetry_Record record;
        if (ReadBySequence(sequence, &record) == 0) {
            count++;
        }
    }

    return count;
}

/* Resolve an oldest-first browse index to its NVS sequence and record. */
static int FindRecordAt(uint8_t index_from_oldest, uint32_t *sequence_out,
                        struct Telemetry_Record *record_out)
{
    if (!log_ready || sequence_out == NULL || record_out == NULL) {
        return -ENODEV;
    }

    uint8_t count = 0U;
    for (int32_t age = FLASH_LOG_CAPACITY - 1; age >= 0; age--) {
        uint32_t sequence = next_sequence - 1U - (uint32_t)age;
        struct Telemetry_Record record;
        if (ReadBySequence(sequence, &record) != 0) {
            continue;
        }
        if (count == index_from_oldest) {
            *sequence_out = sequence;
            *record_out = record;
            return 0;
        }
        count++;
    }
    return -ENOENT;
}

/* Print one saved record in chronological order, with zero as the oldest. */
int Flash_Log_PrintAt(uint8_t index_from_oldest)
{
    uint8_t count = Flash_Log_Count();
    if (!log_ready || index_from_oldest >= count) {
        printk("#LOG No stored record at that position.\n");
        return -ENOENT;
    }

    uint32_t sequence;
    struct Telemetry_Record r;
    int ret = FindRecordAt(index_from_oldest, &sequence, &r);
    if (ret != 0) {
        printk("#LOG Stored record is unavailable or invalid.\n");
        return ret;
    }
    ARG_UNUSED(sequence);

    printk("#LOG record %u of %u (oldest first)\n",
           (unsigned int)(index_from_oldest + 1U), (unsigned int)count);
    if (r.utc_valid) {
        printk("#LOG UTC %02u:%02u:%02u | uptime %u s | state %s\n",
               r.utc_hours, r.utc_minutes, r.utc_seconds,
               (unsigned int)r.uptime_seconds,
               r.state == DRONE_FLYING ? "FLYING" :
               r.state == DRONE_PROBLEM ? "PROBLEM" : "IDLE");
    } else {
        printk("#LOG UTC unavailable | uptime %u s | state %s\n",
               (unsigned int)r.uptime_seconds,
               r.state == DRONE_FLYING ? "FLYING" :
               r.state == DRONE_PROBLEM ? "PROBLEM" : "IDLE");
    }
    printk("#LOG GPS fix %u, satellites %u, lat %.6f, lon %.6f, alt %.1f m\n",
           r.gps_fix, r.satellites, (double)r.latitude,
           (double)r.longitude, (double)r.altitude);
    printk("#LOG Local ENU (m): %.1f, %.1f, %.1f | attitude (deg): %.1f, %.1f, %.1f\n",
           (double)r.x, (double)r.y, (double)r.z,
           (double)r.roll, (double)r.pitch, (double)r.yaw);
    printk("#LOG Accel %.2f m/s2 | gyro %.2f deg/s | light %.1f%% | temp %.1f C | RH %.1f%%\n",
           (double)r.accel_magnitude, (double)r.gyro_magnitude,
           (double)r.light, (double)r.temperature, (double)r.humidity);
    printk("#LOG Invalid-data mask: 0x%04X\n", r.validity);
    return 0;
}

/* Delete one selected entry; NVS stores a tombstone so deletion survives reset. */
int Flash_Log_DeleteAt(uint8_t index_from_oldest)
{
    uint32_t sequence;
    struct Telemetry_Record record;
    int ret = FindRecordAt(index_from_oldest, &sequence, &record);
    if (ret != 0) {
        printk("#LOG No stored record to delete at that position.\n");
        return ret;
    }

    ret = nvs_delete(&log_fs, SlotId(sequence));
    if (ret != 0) {
        printk("#LOG Delete failed: %d\n", ret);
        return ret;
    }

    printk("#LOG Deleted record %u.\n", (unsigned int)sequence);
    return 0;
}
