
/*
 * Application entry point: initialize hardware once, then run the mode loop.
 * Sensor threads collect data while Modes decides when and how to report it.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Management/IMU_Processing.h"
#include "Management/GPS_Processing.h"
#include "Management/Mean_Data_Analysis.h"
#include "advanced mode/Flash_Log.h"
#include "Management/Drone_Status.h"
#include "Management/Modes.h"

#include "Monitoring/Serial_Monitoring.h"
#include "Monitoring/Data_sending.h"

#include "Output/RGB_LED.h"

/* Startup messages are allowed here because the application starts in TEST. */
int main(void)
{
    printk("\n");
    printk("Starting Drone Tracking System...\n");

    Mean_Data_Analysis_Init();
    Drone_Status_Init();

    int flash_log_ret = Flash_Log_Init();
    if (flash_log_ret != 0) {
        printk("Internal flash log unavailable: %d\n", flash_log_ret);
    }

    /* Start in TEST mode; the common-anode LED shows blue. */
    if (RGB_LED_Init() == 0) {
        RGB_LED_SetColor(RGB_BLUE);
    }

    /* Initialize GPS hardware */
    int gps_ret = GPS_Init();

    if (gps_ret == 0)
    {
        printk("GPS initialized successfully\n");

        /* Initialize GPS position and velocity processing */
        int gps_processing_ret = GPS_Processing_Init();

        if (gps_processing_ret == 0)
        {
            printk("GPS processing initialized successfully\n");
        }
        else
        {
            printk("GPS processing initialization failed: %d\n", gps_processing_ret);
        }

        /* Start GPS acquisition thread */
        int thread_ret = GPS_StartThread();

        if (thread_ret == 0)
        {
            printk("GPS thread started successfully\n");
        }
        else
        {
            printk("GPS thread initialization failed: %d\n", thread_ret);
        }
    }
    else
    {
        printk("GPS initialization failed: %d\n", gps_ret);
    }

    /* Initialize and Calibrate IMU */
    /* Calibrate before starting the IMU thread so the bias stays consistent. */
    int imu_ret = IMU_Init();

    if (imu_ret == 0)
    {
        printk("IMU initialized successfully\n");
        printk("Keep the IMU still during calibration\n");
        k_sleep(K_SECONDS(1)); // I allow a short settling time before measuring the stationary gyro bias.

        imu_ret = IMU_Calibrate();

        if (imu_ret == 0)
        {
            printk("IMU calibrated successfully\n");

            imu_ret = IMU_Processing_Start();

            if (imu_ret == 0)
            {
                printk("IMU processing started successfully\n");
            }
            else
            {
                printk("IMU processing failed: %d\n", imu_ret);
            }
        }
        else
        {
            printk("IMU calibration failed: %d\n", imu_ret);
        }
    }
    else
    {
        printk("IMU initialization failed\n");
    }

    /* Initialize LDR */
    if (LDR_Init() == 0)
    {
        printk("LDR initialized successfully\n");
    }
    else
    {
        printk("LDR initialization failed\n");
    }

    /* Initialize temperature and humidity sensor */
    if (TH_Init() == 0)
    {
        printk("Temperature/Humidity initialized successfully\n");
    }
    else
    {
        printk("Temperature/Humidity initialization failed\n");
    }

    printk("\nHardware initialization completed.\n");

    int modes_ret = Modes_Init();
    if (modes_ret != 0) {
        printk("Button interrupt setup failed: %d; remaining in TEST\n", modes_ret);
    }

    /*
     * A smaller Zephyr priority number has higher priority.
     * Main uses 10, so sensor threads at 5 can interrupt serial printing.
     */
    /* Let the sensor threads run while a long text report is printing. */
    k_thread_priority_set(k_current_get(), 10); // I give main a lower priority than the sensor threads so reporting does not take priority over sampling.

    while (1)
    {

        /* Hardware setup is not repeated when B1 changes the operating mode. */
        /* Modes_Run updates the active mode and handles queued B1/B2/B3 events. */
        int64_t wake_ms = Modes_Run();
        /* Sleep until that uptime, giving the CPU to other ready threads. */
        k_sleep(K_TIMEOUT_ABS_MS(wake_ms));
    }

    return 0;
}
