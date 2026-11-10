#ifndef LDR_H
#define LDR_H

struct LDR_Data {
    int raw;
    int millivolts;
    float light_percentage;
};

int LDR_Init(void);
int LDR_Read(struct LDR_Data *data);

void LDR_SetCalibration(int dark_raw, int bright_raw);

#endif