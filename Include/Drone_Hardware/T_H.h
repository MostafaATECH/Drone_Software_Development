#ifndef T_H_H
#define T_H_H

struct TH_Data {
    float temperature;
    float humidity;
};

int TH_Init(void);
int TH_Read(struct TH_Data *data);

#endif