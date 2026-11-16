/*
 * B1 selects the operating mode. Mode controls reporting and the LED colour.
 * Drone_Status separately decides IDLE/FLYING/PROBLEM from the sensor readings.
 */
#include "Management/Modes.h"
#include "Management/Drone_Status.h"
#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"
#include "Monitoring/Serial_Monitoring.h"
#include "Monitoring/Data_sending.h"
#include "Output/RGB_LED.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <errno.h>
#include <stdbool.h>

#define BUTTON_POLL_MS       20 // I check B1 often enough to respond quickly while sleeping between checks.
#define BUTTON_DEBOUNCE_MS   40 // I wait for a stable button level so contact bounce is not counted as extra presses.
#define SLOW_SENSOR_MS       2000 // I read LDR and TH every two seconds, within the project's suggested slow-sensor interval.
#define TEST_REPORT_MS       2000 // I print TEST diagnostics every two seconds, as required by the project.
#define NORMAL_REPORT_MS     5000 // I print NORMAL telemetry every five seconds, as required by the project.
#define SIMU_REPORT_MS       100 // I send simulator frames every 100 ms to meet the required 10 Hz rate.

/* sw0 is the onboard B1 button from Zephyr's board definition. */
static const struct gpio_dt_spec mode_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);

static enum Operating_Mode current_mode = MODE_TEST;
static struct Modes_Data latest_data;
static int64_t next_report_ms;
static bool button_ready;
/* Last electrical reading and last reading accepted after the debounce time. */
static int button_last;
static int button_stable;
static int64_t button_changed_ms;
/* Remember the output colour so unchanged colours do not rewrite the GPIO pins. */
static int previous_color = -1;

/* Only hold this lock while copying data, never during a slow sensor read. */
K_MUTEX_DEFINE(sensor_data_mutex);
K_THREAD_STACK_DEFINE(slow_sensor_stack, 1536); // I reserve space for LDR/TH driver calls; I still need to measure stack use.
static struct k_thread slow_sensor_thread;

/* Read LDR and TH independently of how often the current mode prints reports. */
static void Slow_Sensor_Thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    /* Read once per period and keep the last successful values if a read fails. */
    while (1) {
        int64_t next_read_ms = k_uptime_get() + SLOW_SENSOR_MS;
        struct LDR_Data ldr = {0};
        struct TH_Data th = {0};

        /* Slow I2C reads must not delay simulator frames or B1 checks. */
        int ldr_ret = LDR_Read(&ldr);
        int th_ret = TH_Read(&th);

        k_mutex_lock(&sensor_data_mutex, K_FOREVER);
        /* Keep current errors too, so old cached values are not mistaken for new ones. */
        latest_data.ldr_ret = ldr_ret;
        latest_data.th_ret = th_ret;
        if (ldr_ret == 0) {
            latest_data.ldr = ldr;
        }
        if (th_ret == 0) {
            latest_data.th = th;
        }
        k_mutex_unlock(&sensor_data_mutex);

        /* Count each new valid measurement once, not each printed copy. */
        if (ldr_ret == 0) {
            Mean_Data_Analysis_AddLight(&ldr);
        }
        if (th_ret == 0) {
            Mean_Data_Analysis_AddEnvironment(&th);
        }

        k_sleep(K_TIMEOUT_ABS_MS(next_read_ms));
    }
}

/* Accept a button change only after it stays stable for 40 ms. */
static void Modes_CheckButton(int64_t now_ms)
{
    if (!button_ready) {
        return;
    }

    /* Zephyr handles active-low: 1 means B1 is pressed. */
    int pressed = gpio_pin_get_dt(&mode_button);
    if (pressed < 0) {
        return;
    }

    if (pressed != button_last) {
        button_last = pressed;
        button_changed_ms = now_ms;
    }

    if (pressed == button_stable ||
        now_ms - button_changed_ms < BUTTON_DEBOUNCE_MS) {
        return;
    }

    button_stable = pressed;
    /* Releases are remembered but do not advance the mode. */
    if (!pressed) {
        return;
    }

    /* One stable press advances once; holding B1 does not repeat. */
    switch (current_mode) {
    case MODE_TEST:
        current_mode = MODE_NORMAL;
        break;
    case MODE_NORMAL:
        current_mode = MODE_SIMU;
        break;
    default:
        current_mode = MODE_TEST;
        break;
    }

    /* Start/stop statistics with the mode, without resetting IMU/GPS processing. */
    Mean_Data_Analysis_SetEnabled(current_mode == MODE_NORMAL);
    next_report_ms = now_ms;
}

/* Start in TEST, create the slow-sensor thread once, and configure B1. */
int Modes_Init(void)
{
    current_mode = MODE_TEST;
    /* No successful reading is available yet; do not treat zeroed fields as valid. */
    latest_data.gps_ret = -EAGAIN;
    latest_data.position_ret = -EAGAIN;
    latest_data.imu_ret = -EAGAIN;
    latest_data.ldr_ret = -EAGAIN;
    latest_data.th_ret = -EAGAIN;
    next_report_ms = k_uptime_get() + TEST_REPORT_MS;
    Mean_Data_Analysis_SetEnabled(false);

    /* Acquisition starts once and continues through mode changes. */
    k_thread_create(&slow_sensor_thread, slow_sensor_stack,
                    K_THREAD_STACK_SIZEOF(slow_sensor_stack),
                    Slow_Sensor_Thread, NULL, NULL, NULL, 5, 0, K_NO_WAIT); // I use the other sensor threads' priority and start this thread immediately.

    if (!gpio_is_ready_dt(&mode_button)) {
        return -ENODEV;
    }
    int ret = gpio_pin_configure_dt(&mode_button, GPIO_INPUT);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_pin_get_dt(&mode_button);
    if (ret < 0) {
        return ret;
    }
    /* A button already held at startup must be released before it can advance. */
    button_last = button_stable = ret;
    button_changed_ms = k_uptime_get();
    button_ready = true;
    return 0;
}

/* Reports use this to identify the current operating mode. */
enum Operating_Mode Modes_Get(void)
{
    return current_mode;
}

/* Copy the shared readings and errors together for a report. */
void Modes_GetData(struct Modes_Data *data)
{
    if (data == NULL) {
        return;
    }
    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    *data = latest_data;
    k_mutex_unlock(&sensor_data_mutex);
}

/* Main calls this repeatedly; its return value tells main when to wake next. */
int64_t Modes_Run(void)
{
    int64_t now_ms = k_uptime_get();
    Modes_CheckButton(now_ms);

    /* Process new GPS fixes in every mode; repeated updates are ignored. */
    GPS_Processing_Update();
    struct GPS_ProcessedData gps_processed = {0};
    int position_ret = GPS_Processing_GetData(&gps_processed);

    struct GPS_Data gps = {0};
    struct IMU_Data imu = {0};
    int gps_ret = GPS_GetData(&gps);
    int imu_ret = IMU_Processing_GetData(&imu);

    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    latest_data.gps = gps;
    latest_data.gps_processed = gps_processed;
    latest_data.position_ret = position_ret;
    latest_data.imu = imu;
    latest_data.gps_ret = gps_ret;
    latest_data.imu_ret = imu_ret;
    int ldr_ret = latest_data.ldr_ret;
    int th_ret = latest_data.th_ret;
    k_mutex_unlock(&sensor_data_mutex);

    /* State detection runs in every mode, independently of printing. */
    Drone_Status_Update(&imu, imu_ret, gps_ret, ldr_ret, th_ret, now_ms);

    /* TEST/SIMU colours override the state colour; NORMAL shows the state. */
    enum RGB_Color color;
    if (current_mode == MODE_TEST) {
        color = RGB_BLUE;
    } else if (current_mode == MODE_SIMU) {
        color = RGB_PURPLE;
    } else if (Drone_Status_Get() == DRONE_PROBLEM) {
        color = RGB_RED;
    } else if (Drone_Status_Get() == DRONE_FLYING) {
        color = RGB_YELLOW;
    } else {
        color = RGB_GREEN;
    }
    if ((int)color != previous_color && RGB_LED_SetColor(color) == 0) {
        previous_color = color;
    }

    if (current_mode == MODE_NORMAL) {
        Mean_Data_Analysis_PrintIfReady();
    }

    /* Exactly one output format is selected, so text is not mixed into SIMU. */
    if (now_ms >= next_report_ms) {
        int period_ms;
        if (current_mode == MODE_SIMU) {
            Data_Sending_Run();
            period_ms = SIMU_REPORT_MS;
        } else {
            Serial_Monitoring_Run();
            period_ms = current_mode == MODE_TEST ?
                        TEST_REPORT_MS : NORMAL_REPORT_MS;
        }

        /* Use a deadline so printing time is not added to each period. */
        next_report_ms += period_ms;
        now_ms = k_uptime_get();
        /* After an overrun, avoid sending a burst of overdue reports. */
        if (next_report_ms <= now_ms) {
            next_report_ms = now_ms + period_ms;
        }
    }

    /* Wake for B1 checks, or earlier if a report is due. */
    int64_t wake_ms = k_uptime_get() + BUTTON_POLL_MS;
    return next_report_ms < wake_ms ? next_report_ms : wake_ms;
}
