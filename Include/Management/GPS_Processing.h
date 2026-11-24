
#ifndef GPS_PROCESSING_H
#define GPS_PROCESSING_H

#include <stdbool.h>

struct GPS_ProcessedData {
    double x;
    double y;
    double z;

    double vx;
    double vy;
    double vz;

    bool valid;
};

/* Reset the local GPS coordinate origin and processing history. */
int GPS_Processing_Init(void);

/* Process the latest GPS fix only when a new GGA sentence is available. */
int GPS_Processing_Update(void);

/* Obtain the latest calculated position and velocity. */
int GPS_Processing_GetData(struct GPS_ProcessedData *data);

#endif
