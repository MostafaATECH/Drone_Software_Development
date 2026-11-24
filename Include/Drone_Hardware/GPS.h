#ifndef GPS_H
#define GPS_H

#include <stdbool.h>
#include <stdint.h>


/* GPS data structure */
struct GPS_Data {
    double latitude;
    double longitude;

    double altitude;

    int satellites;

    int hours;
    int minutes;
    int seconds;

    uint32_t update_id; /* Increases whenever a new GGA sentence is parsed, so we dont calculate velocity for repeated reads */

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

