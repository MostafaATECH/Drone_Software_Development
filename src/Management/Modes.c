/*
 * B1 selects the operating mode. Mode controls reporting and the LED colour.
 * Drone_Status separately decides IDLE/FLYING/PROBLEM from the sensor readings.
 */
#include "Management/Modes.h"
#include "Management/Drone_Status.h"
#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"
#include "advanced mode/Flash_Log.h"
#include "Monitoring/Serial_Monitoring.h"
#include "Monitoring/Data_sending.h"
#include "Output/RGB_LED.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <errno.h>
#include <stdbool.h>

#define APP_CYCLE_MS         20 // Main loop cadence for state processing; B1 itself is interrupt-driven.
#define BUTTON_DEBOUNCE_MS   40 // I wait for a stable button level so contact bounce is not counted as extra presses.
#define SLOW_SENSOR_MS       2000 // I read LDR and TH every two seconds, within the project's suggested slow-sensor interval.
#define TEST_REPORT_MS       2000 // I print TEST diagnostics every two seconds, as required by the project.
#define NORMAL_REPORT_MS     5000 // I print NORMAL telemetry every five seconds, as required by the project.
#define SIMU_REPORT_MS       100 // I send simulator frames every 100 ms to meet the required 10 Hz rate.

/* sw0 (B1) changes mode; sw1 (B2) requests a saved log record. */
static const struct gpio_dt_spec mode_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec log_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);

static enum Operating_Mode current_mode = MODE_TEST;
static struct Modes_Data latest_data;
static int64_t next_report_ms;
/* Debounced GPIO transitions are queued for handling by the main loop. */
static int mode_button_stable;
static int log_button_stable;
static uint8_t log_cursor;
/* Remember the output colour so unchanged colours do not rewrite the GPIO pins. */
static int previous_color = -1;

/* Only hold this lock while copying data, never during a slow sensor read. */
K_MUTEX_DEFINE(sensor_data_mutex);
K_THREAD_STACK_DEFINE(slow_sensor_stack, 1536); // I reserve space for LDR/TH driver calls; I still need to measure stack use.
static struct k_thread slow_sensor_thread;

struct Button_Event {
    bool log_button;
    bool pressed;
    int64_t timestamp_ms;
};

K_MSGQ_DEFINE(button_event_queue, sizeof(struct Button_Event), 8, 4);
static struct gpio_callback button_gpio_callback;
static struct k_work_delayable button_debounce_work;

static void Modes_ButtonInterrupt(const struct device *port,
                                 struct gpio_callback *callback,
                                 gpio_port_pins_t pins);
static void Modes_ButtonDebounceWork(struct k_work *work);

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

        /* Slow I2C reads must not delay simulator frames or B1 event handling. */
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

/* Either button edge restarts the shared debounce timer. */
static void Modes_ButtonInterrupt(const struct device *port,
                                 struct gpio_callback *callback,
                                 gpio_port_pins_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(callback);
    if ((pins & (BIT(mode_button.pin) | BIT(log_button.pin))) != 0U) {
        k_work_reschedule(&button_debounce_work, K_MSEC(BUTTON_DEBOUNCE_MS));
    }
}

/* Sample both buttons after debounce and queue any stable transition. */
static void Modes_ButtonDebounceWork(struct k_work *work)
{
    ARG_UNUSED(work);

    int pressed = gpio_pin_get_dt(&mode_button);
    if (pressed >= 0 && pressed != mode_button_stable) {
        mode_button_stable = pressed;
        struct Button_Event event = {
            .log_button = false,
            .pressed = pressed != 0,
            .timestamp_ms = k_uptime_get(),
        };
        if (k_msgq_put(&button_event_queue, &event, K_NO_WAIT) != 0) {
            printk("B1 event queue full; button transition ignored.\n");
        }
    }

    pressed = gpio_pin_get_dt(&log_button);
    if (pressed >= 0 && pressed != log_button_stable) {
        log_button_stable = pressed;
        struct Button_Event event = {
            .log_button = true,
            .pressed = pressed != 0,
            .timestamp_ms = k_uptime_get(),
        };
        if (k_msgq_put(&button_event_queue, &event, K_NO_WAIT) != 0) {
            printk("B2 event queue full; button transition ignored.\n");
        }
    }
}

/* Apply queued transitions in main context, keeping mode state out of the ISR. */
static void Modes_ProcessButtonEvents(void)
{
    struct Button_Event event;
    while (k_msgq_get(&button_event_queue, &event, K_NO_WAIT) == 0) {
        if (event.log_button) {
            if (!event.pressed) {
                continue;
            }
            uint8_t count = Flash_Log_Count();
            if (count == 0U) {
                Flash_Log_PrintRecent(0);
            } else {
                if (log_cursor >= count) {
                    log_cursor = 0;
                }
                Flash_Log_PrintRecent(log_cursor);
                log_cursor = (uint8_t)((log_cursor + 1U) % count);
            }
            continue;
        }

        /* B1 advances mode on press; its release only completes debounce. */
        if (!event.pressed) {
            continue;
        }

        /* One debounced press advances once; holding B1 does not repeat. */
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

        /* Keep stats and report timing aligned with the accepted button edge. */
        Mean_Data_Analysis_SetEnabled(current_mode == MODE_NORMAL);
        next_report_ms = event.timestamp_ms;
    }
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

    /* Sensor acquisition continues even if B1 interrupt setup reports an error. */
    k_thread_create(&slow_sensor_thread, slow_sensor_stack,
                    K_THREAD_STACK_SIZEOF(slow_sensor_stack),
                    Slow_Sensor_Thread, NULL, NULL, NULL, 5, 0, K_NO_WAIT);

    if (!gpio_is_ready_dt(&mode_button) || !gpio_is_ready_dt(&log_button)) {
        return -ENODEV;
    }
    int ret = gpio_pin_configure_dt(&mode_button, GPIO_INPUT);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_pin_configure_dt(&log_button, GPIO_INPUT);
    if (ret < 0) {
        return ret;
    }

    /* A button held at startup must be released before its next press counts. */
    mode_button_stable = gpio_pin_get_dt(&mode_button);
    log_button_stable = gpio_pin_get_dt(&log_button);
    if (mode_button_stable < 0 || log_button_stable < 0) {
        return -EIO;
    }
    k_work_init_delayable(&button_debounce_work, Modes_ButtonDebounceWork);
    gpio_init_callback(&button_gpio_callback, Modes_ButtonInterrupt,
                       BIT(mode_button.pin) | BIT(log_button.pin));
    if (mode_button.port != log_button.port) {
        return -ENOTSUP;
    }
    ret = gpio_add_callback(mode_button.port, &button_gpio_callback);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_pin_interrupt_configure_dt(&mode_button, GPIO_INT_EDGE_BOTH);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_pin_interrupt_configure_dt(&log_button, GPIO_INT_EDGE_BOTH);
    if (ret < 0) {
        return ret;
    }
    /* Catch a transition that may have happened while the interrupt was armed. */
    k_work_reschedule(&button_debounce_work, K_MSEC(BUTTON_DEBOUNCE_MS));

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
    Modes_ProcessButtonEvents();
    int64_t now_ms = k_uptime_get();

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
        struct Modes_Data log_data;
        Modes_GetData(&log_data);
        Flash_Log_Record(&log_data, Drone_Status_Get(),
                         (uint32_t)(now_ms / 1000));
    }

    /* Select the active mode's output; B2 can add an explicit #LOG response. */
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

    /* Keep state processing responsive; B1 transitions arrive through GPIO IRQs. */
    int64_t wake_ms = k_uptime_get() + APP_CYCLE_MS;
    return next_report_ms < wake_ms ? next_report_ms : wake_ms;
}
