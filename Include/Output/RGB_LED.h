#ifndef RGB_LED_H
#define RGB_LED_H

#include "Management/Drone_Status.h"

enum RGB_Color {
    RGB_OFF,
    RGB_RED,
    RGB_GREEN,
    RGB_BLUE,
    RGB_YELLOW,
    RGB_PURPLE
};

/* Set up the three outputs, initially with all colours off. */
int RGB_LED_Init(void);

/* TEST uses blue. Our chosen SIMU colour is purple. */
int RGB_LED_SetColor(enum RGB_Color color);

/* Use this only in NORMAL mode: green, yellow or red. */
int RGB_LED_ShowStatus(enum Drone_State state);

#endif
