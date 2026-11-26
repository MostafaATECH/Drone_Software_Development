#ifndef MEAN_DATA_ANALYSIS_H
#define MEAN_DATA_ANALYSIS_H

#include <stdbool.h>
#include <stdint.h>

#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

/* Start a new analysis window. */
void Mean_Data_Analysis_Init(void);

/* NORMAL starts a fresh window; other modes stop collection and printing. */
void Mean_Data_Analysis_SetEnabled(bool enabled);

/* Add one valid IMU sample to the calculations. */
void Mean_Data_Analysis_AddIMU(const struct IMU_Data *imu);

/* Add one valid light sample to the calculations. */
void Mean_Data_Analysis_AddLight(const struct LDR_Data *ldr);

/* Add one valid temperature and humidity sample. */
void Mean_Data_Analysis_AddEnvironment(const struct TH_Data *environment);

/* Print the results when the 30-second window is complete. */
void Mean_Data_Analysis_PrintIfReady(void);

/* Earliest time the main thread needs to check for a statistics report. */
int64_t Mean_Data_Analysis_NextDeadline(void);

#endif
