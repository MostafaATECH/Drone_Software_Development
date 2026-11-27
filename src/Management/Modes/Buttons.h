#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdbool.h>
#include <stdint.h>

enum Button_Id {
    BUTTON_B1,
    BUTTON_B2,
    BUTTON_B3,
};

/* One debounced press or release. Modes decides what it means. */
struct Button_Event {
    enum Button_Id button;
    bool pressed;
    int64_t timestamp_ms;
};

int Buttons_Init(void);

/* Read one event without waiting. Returns false when the queue is empty. */
bool Buttons_GetEvent(struct Button_Event *event);

#endif
