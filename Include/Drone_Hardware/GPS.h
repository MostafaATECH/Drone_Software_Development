#ifndef GPS_H
#define GPS_H

#include <stdbool.h>

/* GPS data structure */
struct GPS_Data {
    double latitude;
    double longitude;

    float altitude;

    int satellites;

    int hours;
    int minutes;
    int seconds;

    bool fix;
    bool valid;
};

/* GPS initialization */
int GPS_Init(void);

/* GPS reading function */
int GPS_Read(struct GPS_Data *data);

/* Start independent GPS thread */
int GPS_StartThread(void);

/* Obtain latest GPS data */
int GPS_GetData(struct GPS_Data *data);

#endif
