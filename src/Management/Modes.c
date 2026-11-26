/*
 * B1 selects the operating mode. Mode controls reporting and the LED colour.
 * Drone_Status separately decides IDLE/FLYING/PROBLEM from the sensor readings.
 */
#include "Management/Modes.h"
#include "Management/Drone_Status.h"
#include "Management/Mean_Data_Analysis.h"
#include "advanced mode/Flash_Log.h"
#include "Monitoring/Serial_Monitoring.h"
#include "Monitoring/Data_sending.h"
#include "Output/RGB_LED.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <errno.h>
#include <stdbool.h>

#define BUTTON_DEBOUNCE_MS   40 // I wait for a stable button level so contact bounce is not counted as extra presses.
#define SLOW_SENSOR_MS       2000 // I read LDR and TH every two seconds, within the project's suggested slow-sensor interval.
#define TEST_REPORT_MS       2000 // I print TEST diagnostics every two seconds, as required by the project.
#define NORMAL_REPORT_MS     5000 // I print NORMAL telemetry every five seconds, as required by the project.
#define SIMU_REPORT_MS       100 // I send simulator frames every 100 ms to meet the required 10 Hz rate.
#define LOG_LONG_PRESS_MS    1000
#define IMU_CONFIRM_MAX_AGE_MS 100 /* Allow several 20 ms sample periods before treating motion data as stale. */

/* B1 (sw0) changes modes/deletes, B2 (sw1) enters/browses/exits logs, B3 (sw2) advances. */
static const struct gpio_dt_spec mode_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec log_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);
static const struct gpio_dt_spec forward_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw2), gpios);

static enum Operating_Mode current_mode = MODE_TEST;
static enum Operating_Mode mode_before_log = MODE_TEST;
static struct Modes_Data latest_data = {
    .gps_ret = -EAGAIN,
    .position_ret = -EAGAIN,
    .imu_ret = -EAGAIN,
    .ldr_ret = -EAGAIN,
    .th_ret = -EAGAIN,
};
static int64_t next_report_ms;
static int64_t next_status_ms = INT64_MAX;
static int64_t last_imu_ms;
static bool status_started;
static atomic_t gps_update_pending;
/* Debounced GPIO transitions are queued for handling by the main loop. */
static int mode_button_stable;
static int log_button_stable;
static int forward_button_stable;
static uint8_t log_cursor;
static int64_t mode_button_pressed_ms;
static int64_t log_button_pressed_ms;
static enum Operating_Mode mode_at_log_press;
static enum Operating_Mode mode_at_mode_press;
/* Remember the output colour so unchanged colours do not rewrite the GPIO pins. */
static int previous_color = -1;

/* Only hold this lock while copying data, never during a slow sensor read. */
K_MUTEX_DEFINE(sensor_data_mutex);
/* Coalesce wakeups while keeping individual button transitions in their queue. */
K_SEM_DEFINE(modes_work, 0, 1);
K_THREAD_STACK_DEFINE(slow_sensor_stack, 1536); // I reserve space for LDR/TH driver calls; I still need to measure stack use.
static struct k_thread slow_sensor_thread;

enum Button_Id {
    BUTTON_MODE,
    BUTTON_LOG,
    BUTTON_FORWARD,
};

struct Button_Event {
    enum Button_Id button;
    bool pressed;
    int64_t timestamp_ms;
};

K_MSGQ_DEFINE(button_event_queue, sizeof(struct Button_Event), 8, 4);
static struct gpio_callback mode_button_callback;
static struct gpio_callback log_button_callback;
static struct gpio_callback forward_button_callback;
static struct k_work_delayable button_debounce_work;

static void Modes_ButtonInterrupt(const struct device *port,
                                 struct gpio_callback *callback,
                                 gpio_port_pins_t pins);
static void Modes_ButtonDebounceWork(struct k_work *work);

/* Called under sensor_data_mutex by the producers and the confirmation timeout. */
static bool Modes_UpdateStatusLocked(int64_t now_ms)
{
    if (!status_started) {
        return false;
    }

    int64_t previous_deadline = next_status_ms;
    enum Drone_State previous_state = Drone_Status_Get();
    /* Wait for a fresh sample before confirming motion if the IMU has stalled.
     * Explicit sensor errors still follow the usual PROBLEM confirmation time.
     */
    if (latest_data.imu_ret == 0 && now_ms - last_imu_ms > IMU_CONFIRM_MAX_AGE_MS &&
        (latest_data.gps_ret == 0 || latest_data.gps_ret == -EAGAIN) &&
        latest_data.ldr_ret == 0 && latest_data.th_ret == 0) {
        Drone_Status_ResetMotionConfirmation();
        next_status_ms = INT64_MAX;
    } else {
        next_status_ms = Drone_Status_Update(&latest_data.imu, latest_data.imu_ret,
                                            latest_data.gps_ret, latest_data.ldr_ret,
                                            latest_data.th_ret, now_ms);
    }

    return previous_deadline != next_status_ms || previous_state != Drone_Status_Get();
}

void Modes_PublishIMU(const struct IMU_Data *sample, int ret)
{
    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    int64_t now_ms = k_uptime_get();
    if (ret == 0) {
        if (latest_data.imu_ret == 0 && now_ms - last_imu_ms > IMU_CONFIRM_MAX_AGE_MS) {
            Drone_Status_ResetMotionConfirmation();
        }
        latest_data.imu = *sample;
        last_imu_ms = now_ms;
    }
    latest_data.imu_ret = ret;
    bool changed = Modes_UpdateStatusLocked(now_ms);
    k_mutex_unlock(&sensor_data_mutex);

    /* Checking each new sample here avoids waking the main thread at 50 Hz. */
    if (changed) {
        k_sem_give(&modes_work);
    }
}

void Modes_NotifyGPS(void)
{
    atomic_set(&gps_update_pending, 1);
    k_sem_give(&modes_work);
}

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
        bool changed = Modes_UpdateStatusLocked(k_uptime_get());
        k_mutex_unlock(&sensor_data_mutex);
        if (changed) {
            k_sem_give(&modes_work);
        }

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

/* Any B1/B2/B3 edge restarts the shared debounce timer. */
static void Modes_ButtonInterrupt(const struct device *port,
                                 struct gpio_callback *callback,
                                 gpio_port_pins_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(callback);
    ARG_UNUSED(pins);
    k_work_reschedule(&button_debounce_work, K_MSEC(BUTTON_DEBOUNCE_MS));
}

/* Sample the three buttons after debounce and queue stable transitions. */
static void Modes_ButtonDebounceWork(struct k_work *work)
{
    ARG_UNUSED(work);

    int pressed = gpio_pin_get_dt(&mode_button);
    if (pressed >= 0 && pressed != mode_button_stable) {
        mode_button_stable = pressed;
        struct Button_Event event = {
            .button = BUTTON_MODE,
            .pressed = pressed != 0,
            .timestamp_ms = k_uptime_get(),
        };
        if (k_msgq_put(&button_event_queue, &event, K_NO_WAIT) != 0) {
            printk("B1 event queue full; button transition ignored.\n");
        } else {
            k_sem_give(&modes_work);
        }
    }

    pressed = gpio_pin_get_dt(&log_button);
    if (pressed >= 0 && pressed != log_button_stable) {
        log_button_stable = pressed;
        struct Button_Event event = {
            .button = BUTTON_LOG,
            .pressed = pressed != 0,
            .timestamp_ms = k_uptime_get(),
        };
        if (k_msgq_put(&button_event_queue, &event, K_NO_WAIT) != 0) {
            printk("B2 event queue full; button transition ignored.\n");
        } else {
            k_sem_give(&modes_work);
        }
    }

    pressed = gpio_pin_get_dt(&forward_button);
    if (pressed >= 0 && pressed != forward_button_stable) {
        forward_button_stable = pressed;
        struct Button_Event event = {
            .button = BUTTON_FORWARD,
            .pressed = pressed != 0,
            .timestamp_ms = k_uptime_get(),
        };
        if (k_msgq_put(&button_event_queue, &event, K_NO_WAIT) != 0) {
            printk("B3 event queue full; button transition ignored.\n");
        } else {
            k_sem_give(&modes_work);
        }
    }
}

/* Show the current chronological selection, or explain that the ring is empty. */
static void Modes_ShowSelectedLog(void)
{
    uint8_t count = Flash_Log_Count();
    if (count == 0U) {
        log_cursor = 0U;
        Flash_Log_PrintAt(0U);
        return;
    }
    if (log_cursor >= count) {
        log_cursor = (uint8_t)(count - 1U);
    }
    Flash_Log_PrintAt(log_cursor);
}

/* B2 enters log mode, browses backward there, or restores the prior mode. */
static void Modes_HandleLogButton(const struct Button_Event *event)
{
    if (event->pressed) {
        log_button_pressed_ms = event->timestamp_ms;
        mode_at_log_press = current_mode;
        if (current_mode != MODE_ADVANCED) {
            mode_before_log = current_mode;
            current_mode = MODE_ADVANCED;
            Mean_Data_Analysis_SetEnabled(false);
            log_cursor = 0U;
            Modes_ShowSelectedLog();
            next_report_ms = event->timestamp_ms;
        }
        return;
    }

    /* Ignore the release belonging to the B2 press that entered log mode. */
    if (mode_at_log_press != MODE_ADVANCED || current_mode != MODE_ADVANCED) {
        return;
    }

    if (event->timestamp_ms - log_button_pressed_ms >= LOG_LONG_PRESS_MS) {
        current_mode = mode_before_log;
        Mean_Data_Analysis_SetEnabled(current_mode == MODE_NORMAL);
        next_report_ms = event->timestamp_ms;
        printk("#LOG Returning to the previous mode.\n");
        return;
    }

    /* A short B2 press moves backward to the previous (older) entry. */
    uint8_t count = Flash_Log_Count();
    if (count > 0U) {
        log_cursor = log_cursor == 0U ? (uint8_t)(count - 1U) :
                     (uint8_t)(log_cursor - 1U);
    }
    Modes_ShowSelectedLog();
}

/* B1 cycles modes normally and deletes the selected entry on a long log-mode press. */
static void Modes_HandleModeButton(const struct Button_Event *event)
{
    if (event->pressed) {
        mode_button_pressed_ms = event->timestamp_ms;
        mode_at_mode_press = current_mode;
        if (current_mode == MODE_ADVANCED) {
            return;
        }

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
        Mean_Data_Analysis_SetEnabled(current_mode == MODE_NORMAL);
        next_report_ms = event->timestamp_ms;
        return;
    }

    if (mode_at_mode_press == MODE_ADVANCED &&
        current_mode == MODE_ADVANCED &&
        event->timestamp_ms - mode_button_pressed_ms >= LOG_LONG_PRESS_MS) {
        if (Flash_Log_DeleteAt(log_cursor) == 0) {
            uint8_t count = Flash_Log_Count();
            if (count == 0U) {
                log_cursor = 0U;
            } else if (log_cursor >= count) {
                log_cursor = (uint8_t)(count - 1U);
            }
            Modes_ShowSelectedLog();
        }
    }
}

/* Apply queued transitions in main context, keeping mode state out of the ISR. */
static void Modes_ProcessButtonEvents(void)
{
    struct Button_Event event;
    while (k_msgq_get(&button_event_queue, &event, K_NO_WAIT) == 0) {
        switch (event.button) {
        case BUTTON_MODE:
            Modes_HandleModeButton(&event);
            break;
        case BUTTON_LOG:
            Modes_HandleLogButton(&event);
            break;
        case BUTTON_FORWARD:
            if (event.pressed && current_mode == MODE_ADVANCED) {
                uint8_t count = Flash_Log_Count();
                if (count > 0U) {
                    log_cursor = (uint8_t)((log_cursor + 1U) % count);
                }
                Modes_ShowSelectedLog();
            }
            break;
        }
    }
}

/* Start in TEST, create the slow-sensor thread, and configure B1/B2/B3 IRQs. */
int Modes_Init(void)
{
    current_mode = MODE_TEST;
    next_report_ms = k_uptime_get() + TEST_REPORT_MS;
    Mean_Data_Analysis_SetEnabled(false);

    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    status_started = true;
    Modes_UpdateStatusLocked(k_uptime_get());
    k_mutex_unlock(&sensor_data_mutex);

    /* Sensor acquisition continues even if button interrupt setup reports an error. */
    k_thread_create(&slow_sensor_thread, slow_sensor_stack,
                    K_THREAD_STACK_SIZEOF(slow_sensor_stack),
                    Slow_Sensor_Thread, NULL, NULL, NULL, 5, 0, K_NO_WAIT);

    if (!gpio_is_ready_dt(&mode_button) || !gpio_is_ready_dt(&log_button) ||
        !gpio_is_ready_dt(&forward_button)) {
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
    ret = gpio_pin_configure_dt(&forward_button, GPIO_INPUT);
    if (ret < 0) {
        return ret;
    }

    /* A button held at startup must be released before its next press counts. */
    mode_button_stable = gpio_pin_get_dt(&mode_button);
    log_button_stable = gpio_pin_get_dt(&log_button);
    forward_button_stable = gpio_pin_get_dt(&forward_button);
    if (mode_button_stable < 0 || log_button_stable < 0 ||
        forward_button_stable < 0) {
        return -EIO;
    }
    k_work_init_delayable(&button_debounce_work, Modes_ButtonDebounceWork);
    gpio_init_callback(&mode_button_callback, Modes_ButtonInterrupt,
                       BIT(mode_button.pin));
    gpio_init_callback(&log_button_callback, Modes_ButtonInterrupt,
                       BIT(log_button.pin));
    gpio_init_callback(&forward_button_callback, Modes_ButtonInterrupt,
                       BIT(forward_button.pin));
    ret = gpio_add_callback(mode_button.port, &mode_button_callback);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_add_callback(log_button.port, &log_button_callback);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_add_callback(forward_button.port, &forward_button_callback);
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
    ret = gpio_pin_interrupt_configure_dt(&forward_button, GPIO_INT_EDGE_BOTH);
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

static void Modes_RefreshGPS(void)
{
    GPS_Processing_Update();
    struct GPS_ProcessedData gps_processed = {0};
    int position_ret = GPS_Processing_GetData(&gps_processed);

    struct GPS_Data gps = {0};
    int gps_ret = GPS_GetData(&gps);

    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    latest_data.gps = gps;
    latest_data.gps_processed = gps_processed;
    latest_data.position_ret = position_ret;
    latest_data.gps_ret = gps_ret;
    k_mutex_unlock(&sensor_data_mutex);
}

/* Process pending events and return the earliest scheduled wakeup. */
int64_t Modes_Run(void)
{
    Modes_ProcessButtonEvents();
    if (atomic_cas(&gps_update_pending, 1, 0)) {
        Modes_RefreshGPS();
    }
    int64_t now_ms = k_uptime_get();

    k_mutex_lock(&sensor_data_mutex, K_FOREVER);
    if (now_ms >= next_status_ms) {
        Modes_UpdateStatusLocked(now_ms);
    }
    int64_t wake_ms = next_status_ms;
    k_mutex_unlock(&sensor_data_mutex);

    /* TEST/SIMU/ADVANCED set mode colours; NORMAL shows the tracker state. */
    enum RGB_Color color;
    if (current_mode == MODE_TEST) {
        color = RGB_BLUE;
    } else if (current_mode == MODE_SIMU) {
        color = RGB_PURPLE;
    } else if (current_mode == MODE_ADVANCED) {
        color = RGB_BLUE;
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
        if (now_ms >= Mean_Data_Analysis_NextDeadline()) {
            Mean_Data_Analysis_PrintIfReady();
        }
        now_ms = k_uptime_get();
        /* A flash deadline is the only reason to copy a logging snapshot. */
        if (now_ms >= Flash_Log_NextDeadline(now_ms)) {
            struct Modes_Data log_data;
            Modes_GetData(&log_data);
            Flash_Log_Record(&log_data, Drone_Status_Get(), now_ms);
        }
        wake_ms = MIN(wake_ms, Mean_Data_Analysis_NextDeadline());
        wake_ms = MIN(wake_ms, Flash_Log_NextDeadline(k_uptime_get()));
    }

    /* The log browser stays quiet until a button requests a record. */
    if (current_mode != MODE_ADVANCED && k_uptime_get() >= next_report_ms) {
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

    return current_mode == MODE_ADVANCED ? wake_ms : MIN(wake_ms, next_report_ms);
}

void Modes_WaitForWork(int64_t wake_ms)
{
    /* An event arriving just before this wait leaves a token, so it is not lost. */
    k_sem_take(&modes_work, wake_ms == INT64_MAX ? K_FOREVER : K_TIMEOUT_ABS_MS(wake_ms));
}
