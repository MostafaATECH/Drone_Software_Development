#ifndef GPS_H
#define GPS_H

#include <stdbool.h>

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

int GPS_Init(void);
int GPS_Read(struct GPS_Data *data);

#endif