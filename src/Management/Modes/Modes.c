/* Decide what each operating mode does and when the main loop should wake again. */
#include "Management/Modes.h"
#include "Management/Buttons.h"
#include "Management/Drone_Status.h"
#include "Management/Mean_Data_Analysis.h"
#include "Management/Modes_Internal.h"
#include "Management/Sensor_Data.h"
#include "advanced mode/Flash_Log.h"
#include "Monitoring/Serial_Monitoring.h"
#include "Monitoring/Data_sending.h"
#include "Output/RGB_LED.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#define TEST_REPORT_MS   2000
#define NORMAL_REPORT_MS 5000
#define SIMU_REPORT_MS    100
#define LOG_LONG_PRESS_MS 1000

static enum Operating_Mode current_mode = MODE_TEST;
static enum Operating_Mode mode_before_log = MODE_TEST;
static int64_t next_report_ms;
static uint8_t log_cursor;
static int64_t mode_button_pressed_ms;
static int64_t log_button_pressed_ms;
static enum Operating_Mode mode_at_log_press;
static enum Operating_Mode mode_at_mode_press;

/* Remember the output colour so unchanged colours do not rewrite the GPIO pins. */
static int previous_color = -1;

/* One wake-up can cover several events. Button presses stay in the button queue. */
K_SEM_DEFINE(modes_work, 0, 1);

static void Modes_ChangeMode(enum Operating_Mode mode, int64_t timestamp_ms)
{
    current_mode = mode;
    /* Each entry into NORMAL starts a fresh statistics window. */
    Mean_Data_Analysis_SetEnabled(mode == MODE_NORMAL);
    next_report_ms = timestamp_ms;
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

/* B2 enters ADVANCED, browses backward there, or restores the previous mode. */
static void Modes_HandleLogButton(const struct Button_Event *event)
{
    if (event->pressed) {
        log_button_pressed_ms = event->timestamp_ms;
        mode_at_log_press = current_mode;
        if (current_mode != MODE_ADVANCED) {
            mode_before_log = current_mode;
            Modes_ChangeMode(MODE_ADVANCED, event->timestamp_ms);
            log_cursor = 0U;
            Modes_ShowSelectedLog();
        }
        return;
    }

    /* Ignore the release belonging to the B2 press that entered log mode. */
    if (mode_at_log_press != MODE_ADVANCED || current_mode != MODE_ADVANCED) {
        return;
    }

    if (event->timestamp_ms - log_button_pressed_ms >= LOG_LONG_PRESS_MS) {
        Modes_ChangeMode(mode_before_log, event->timestamp_ms);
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

/* B1 cycles modes, or deletes the selected entry on a long press in ADVANCED. */
static void Modes_HandleModeButton(const struct Button_Event *event)
{
    if (event->pressed) {
        mode_button_pressed_ms = event->timestamp_ms;
        mode_at_mode_press = current_mode;
        if (current_mode == MODE_ADVANCED) {
            return;
        }

        enum Operating_Mode next_mode;
        switch (current_mode) {
        case MODE_TEST:
            next_mode = MODE_NORMAL;
            break;
        case MODE_NORMAL:
            next_mode = MODE_SIMU;
            break;
        default:
            next_mode = MODE_TEST;
            break;
        }
        Modes_ChangeMode(next_mode, event->timestamp_ms);
        return;
    }

    if (mode_at_mode_press == MODE_ADVANCED &&
        current_mode == MODE_ADVANCED &&
        event->timestamp_ms - mode_button_pressed_ms >= LOG_LONG_PRESS_MS) {
        if (Flash_Log_DeleteAt(log_cursor) == 0) {
            Modes_ShowSelectedLog();
        }
    }
}

/* Apply queued events in the main loop so only this thread changes modes. */
static void Modes_ProcessButtonEvents(void)
{
    struct Button_Event event;
    while (Buttons_GetEvent(&event)) {
        switch (event.button) {
        case BUTTON_B1:
            Modes_HandleModeButton(&event);
            break;
        case BUTTON_B2:
            Modes_HandleLogButton(&event);
            break;
        case BUTTON_B3:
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

static void Modes_UpdateLED(void)
{
    /* TEST/SIMU/ADVANCED set mode colours; NORMAL shows the tracker state. */
    enum RGB_Color color;
    if (current_mode == MODE_TEST || current_mode == MODE_ADVANCED) {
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
}

/* NORMAL handles periodic statistics and Flash snapshots. */
static int64_t Modes_RunNormalWork(int64_t now_ms)
{
    if (now_ms >= Mean_Data_Analysis_NextDeadline()) {
        Mean_Data_Analysis_PrintIfReady();
    }

    now_ms = k_uptime_get();
    if (now_ms >= Flash_Log_NextDeadline(now_ms)) {
        struct Sensor_Data log_data;
        Sensor_Data_GetSnapshot(&log_data);
        Flash_Log_Record(&log_data, Drone_Status_Get(), now_ms);
    }

    int64_t next_stats_ms = Mean_Data_Analysis_NextDeadline();
    int64_t next_flash_ms = Flash_Log_NextDeadline(k_uptime_get());
    return MIN(next_stats_ms, next_flash_ms);
}

static void Modes_SendReportIfDue(void)
{
    /* ADVANCED prints records in response to buttons. */
    if (current_mode == MODE_ADVANCED || k_uptime_get() < next_report_ms) {
        return;
    }

    int period_ms;
    if (current_mode == MODE_SIMU) {
        Data_Sending_Run();
        period_ms = SIMU_REPORT_MS;
    } else {
        Serial_Monitoring_Run();
        period_ms = current_mode == MODE_TEST ? TEST_REPORT_MS : NORMAL_REPORT_MS;
    }

    /* Advance from the previous deadline to preserve the report interval. */
    next_report_ms += period_ms;
    int64_t now_ms = k_uptime_get();
    /* After an overrun, avoid sending a burst of overdue reports. */
    if (next_report_ms <= now_ms) {
        next_report_ms = now_ms + period_ms;
    }
}

int Modes_Init(void)
{
    current_mode = MODE_TEST;
    next_report_ms = k_uptime_get() + TEST_REPORT_MS;
    Mean_Data_Analysis_SetEnabled(false);

    /* Start sampling even if button setup returns an error. */
    Sensor_Data_Start();
    return Buttons_Init();
}

enum Operating_Mode Modes_Get(void)
{
    return current_mode;
}

int64_t Modes_Run(void)
{
    Modes_ProcessButtonEvents();
    Sensor_Data_RefreshGPS();

    int64_t now_ms = k_uptime_get();
    int64_t wake_ms = Sensor_Data_CheckStatus(now_ms);
    Modes_UpdateLED();

    if (current_mode == MODE_NORMAL) {
        int64_t normal_wake_ms = Modes_RunNormalWork(now_ms);
        wake_ms = MIN(wake_ms, normal_wake_ms);
    }

    Modes_SendReportIfDue();
    return current_mode == MODE_ADVANCED ? wake_ms : MIN(wake_ms, next_report_ms);
}

void Modes_WakeMain(void)
{
    k_sem_give(&modes_work);
}

void Modes_WaitForWork(int64_t wake_ms)
{
    /* An event arriving just before this wait leaves a token, so it is not lost. */
    k_sem_take(&modes_work, wake_ms == INT64_MAX ? K_FOREVER : K_TIMEOUT_ABS_MS(wake_ms));
}
