/* Control the three common-anode LED channels using simple on/off GPIO outputs. */
#include "Output/RGB_LED.h"

#include <zephyr/drivers/gpio.h>

#include <errno.h>
#include <stdbool.h>

/* The overlay already contains the pins and their active-low setting. */
static const struct gpio_dt_spec red_led =
    GPIO_DT_SPEC_GET(DT_ALIAS(red_led), gpios);
static const struct gpio_dt_spec green_led =
    GPIO_DT_SPEC_GET(DT_ALIAS(green_led), gpios);
static const struct gpio_dt_spec blue_led =
    GPIO_DT_SPEC_GET(DT_ALIAS(blue_led), gpios);

static bool rgb_ready;

/* Set up all channels once; do not select a mode colour until setup succeeds. */
int RGB_LED_Init(void)
{
    rgb_ready = false;

    if (!gpio_is_ready_dt(&red_led) ||
        !gpio_is_ready_dt(&green_led) ||
        !gpio_is_ready_dt(&blue_led)) {
        return -ENODEV;
    }

    /* Inactive means off. For our common anode, the pin starts high. */
    int ret = gpio_pin_configure_dt(&red_led, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        return ret;
    }

    ret = gpio_pin_configure_dt(&green_led, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        return ret;
    }

    ret = gpio_pin_configure_dt(&blue_led, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        return ret;
    }

    rgb_ready = true;
    return 0;
}

/* Select the channels for one colour. RGB_OFF leaves all three channels off. */
int RGB_LED_SetColor(enum RGB_Color color)
{
    if (!rgb_ready) {
        return -ENODEV;
    }

    if (color < RGB_OFF || color > RGB_PURPLE) {
        return -EINVAL;
    }

    /* Yellow mixes red and green. Purple mixes red and blue. */
    bool red_on = color == RGB_RED || color == RGB_YELLOW ||
                  color == RGB_PURPLE;
    bool green_on = color == RGB_GREEN || color == RGB_YELLOW;
    bool blue_on = color == RGB_BLUE || color == RGB_PURPLE;

    /*
     * Here 1 means on and 0 means off.
     * Zephyr handles the inversion from GPIO_ACTIVE_LOW in the overlay:
     * on drives the pin low, and off drives it high.
     */
    int ret = gpio_pin_set_dt(&red_led, red_on);
    if (ret < 0) {
        return ret;
    }

    ret = gpio_pin_set_dt(&green_led, green_on);
    if (ret < 0) {
        return ret;
    }

    return gpio_pin_set_dt(&blue_led, blue_on);
}

/* State-to-colour helper for NORMAL; the caller is responsible for mode selection. */
int RGB_LED_ShowStatus(enum Drone_State state)
{
    /* TEST and SIMU keep their mode colour even when the state changes. */
    /* Do not call this to override blue in TEST or purple in SIMU. */
    switch (state) {
    case DRONE_IDLE:
        return RGB_LED_SetColor(RGB_GREEN);

    case DRONE_FLYING:
        return RGB_LED_SetColor(RGB_YELLOW);

    case DRONE_PROBLEM:
        return RGB_LED_SetColor(RGB_RED);

    default:
        return -EINVAL;
    }
}
