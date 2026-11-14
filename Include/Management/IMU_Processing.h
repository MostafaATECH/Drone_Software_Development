#ifndef IMU_PROCESSING_H
#define IMU_PROCESSING_H

#include "Drone_Hardware/IMU.h"

/* Start the thread that reads and processes the IMU. */
int IMU_Processing_Start(void);

/* Get the latest complete IMU data. */
int IMU_Processing_GetData(struct IMU_Data *data);

#endif