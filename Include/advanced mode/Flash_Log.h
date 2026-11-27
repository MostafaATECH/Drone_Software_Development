#ifndef FLASH_LOG_H
#define FLASH_LOG_H

#include <stdint.h>
#include "Management/Sensor_Data.h"
#include "Management/Drone_Status.h"

/* One entry every 30 seconds; the NVS ring retains the latest 16 entries. */
#define FLASH_LOG_CAPACITY 16

/* Mount the internal-Flash NVS partition and recover the saved record index. */
int Flash_Log_Init(void);

/* Store a telemetry snapshot when the periodic NORMAL-mode interval is due. */
void Flash_Log_Record(const struct Sensor_Data *data, enum Drone_State state,
                      int64_t now_ms);

/* Next log write in uptime milliseconds, or INT64_MAX if flash is unavailable. */
int64_t Flash_Log_NextDeadline(int64_t now_ms);

/* Print one saved record in chronological order; index zero is the oldest. */
int Flash_Log_PrintAt(uint8_t index_from_oldest);

/* Permanently delete the selected record from the NVS ring. */
int Flash_Log_DeleteAt(uint8_t index_from_oldest);

/* Return the number of saved records currently available for browsing. */
uint8_t Flash_Log_Count(void);

#endif
