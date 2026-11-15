#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"

#include "Monitoring/Serial_Monitoring.h"
#include "Monitoring/Data_sending.h"

int main(void)
{
    printk("\n");
    printk("Starting Drone Tracking System...\n");

    Mean_Data_Analysis_Init();

    /* Initialize GPS hardware */
    int gps_ret = GPS_Init();

    if (gps_ret == 0)
    {
        printk("GPS initialized successfully\n");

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
    int imu_ret = IMU_Init();
    if (imu_ret == 0)
    {
        printk("IMU initialized successfully\n");
        printk("Keep the IMU still during calibration\n");
        k_sleep(K_SECONDS(1));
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

    /* TEST MODE: Read sensors every 2 seconds */

    while (1)
    {

        //Serial_Monitoring_Run();
        Data_Sending_Run();

        k_sleep( K_MSEC(100) );
    }

    return 0;
}
