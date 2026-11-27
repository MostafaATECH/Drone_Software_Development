/* Turn board GPIO interrupts into debounced button events for the main loop. */
#include "Management/Buttons.h"
#include "Management/Modes_Internal.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <errno.h>

#define BUTTON_DEBOUNCE_MS 40

static const struct gpio_dt_spec button_pins[] = {
    [BUTTON_B1] = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios),
    [BUTTON_B2] = GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios),
    [BUTTON_B3] = GPIO_DT_SPEC_GET(DT_ALIAS(sw2), gpios),
};

static int stable_levels[ARRAY_SIZE(button_pins)];
static struct gpio_callback button_callbacks[ARRAY_SIZE(button_pins)];
static struct k_work_delayable debounce_work;
K_MSGQ_DEFINE(button_event_queue, sizeof(struct Button_Event), 8, 4);

/* Every edge restarts the shared timer so bounce does not count as a press. */
static void Buttons_Interrupt(const struct device *port,
                              struct gpio_callback *callback,
                              gpio_port_pins_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(callback);
    ARG_UNUSED(pins);
    k_work_reschedule(&debounce_work, K_MSEC(BUTTON_DEBOUNCE_MS));
}

/* Read all three inputs after the delay and queue only changes in level. */
static void Buttons_DebounceWork(struct k_work *work)
{
    ARG_UNUSED(work);

    for (size_t i = 0; i < ARRAY_SIZE(button_pins); ++i) {
        int pressed = gpio_pin_get_dt(&button_pins[i]);
        if (pressed < 0 || pressed == stable_levels[i]) {
            continue;
        }

        stable_levels[i] = pressed;
        struct Button_Event event = {
            .button = (enum Button_Id)i,
            .pressed = pressed != 0,
            .timestamp_ms = k_uptime_get(),
        };
        if (k_msgq_put(&button_event_queue, &event, K_NO_WAIT) != 0) {
            printk("B%u event queue full; button transition ignored.\n", (unsigned int)i + 1U);
        } else {
            Modes_WakeMain();
        }
    }
}

int Buttons_Init(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(button_pins); ++i) {
        if (!gpio_is_ready_dt(&button_pins[i])) {
            return -ENODEV;
        }
    }

    for (size_t i = 0; i < ARRAY_SIZE(button_pins); ++i) {
        int ret = gpio_pin_configure_dt(&button_pins[i], GPIO_INPUT);
        if (ret < 0) {
            return ret;
        }
    }

    /* Remember the startup levels so a held button does not count as a new press. */
    for (size_t i = 0; i < ARRAY_SIZE(button_pins); ++i) {
        stable_levels[i] = gpio_pin_get_dt(&button_pins[i]);
        if (stable_levels[i] < 0) {
            return -EIO;
        }
    }

    k_work_init_delayable(&debounce_work, Buttons_DebounceWork);
    for (size_t i = 0; i < ARRAY_SIZE(button_pins); ++i) {
        gpio_init_callback(&button_callbacks[i], Buttons_Interrupt, BIT(button_pins[i].pin));
        int ret = gpio_add_callback(button_pins[i].port, &button_callbacks[i]);
        if (ret < 0) {
            return ret;
        }
    }

    for (size_t i = 0; i < ARRAY_SIZE(button_pins); ++i) {
        int ret = gpio_pin_interrupt_configure_dt(&button_pins[i], GPIO_INT_EDGE_BOTH);
        if (ret < 0) {
            return ret;
        }
    }

    /* Catch a transition that may have happened while the interrupts were armed. */
    k_work_reschedule(&debounce_work, K_MSEC(BUTTON_DEBOUNCE_MS));
    return 0;
}

bool Buttons_GetEvent(struct Button_Event *event)
{
    return k_msgq_get(&button_event_queue, event, K_NO_WAIT) == 0;
}
