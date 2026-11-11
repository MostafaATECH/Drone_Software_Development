#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Monitoring/Serial_Monitoring.h"

int main(void)
{
    printk("\n");
    printk("Starting Drone Tracking System...\n");

printk("\n[MAIN] Calling GPS_Init...\n");

int gps_ret = GPS_Init();

printk("[MAIN] GPS_Init returned: %d\n", gps_ret);

    if (gps_ret == 0) {
         printk("[MAIN] GPS initialized successfully\n");
    }
    else {
    printk("[MAIN] GPS initialization failed: %d\n", gps_ret);
    }

    /* Initialize IMU */
    if (IMU_Init() == 0) {
        printk("IMU initialized successfully\n");
    }
    else {
        printk("IMU initialization failed\n");
    }

    /* Initialize LDR */
    if (LDR_Init() == 0) {
        printk("LDR initialized successfully\n");
    }
    else {
        printk("LDR initialization failed\n");
    }

    /* Initialize temperature and humidity sensor */
    if (TH_Init() == 0) {
        printk("Temperature/Humidity initialized successfully\n");
    }
    else {
        printk("Temperature/Humidity initialization failed\n");
    }

    printk("\nHardware initialization completed.\n");

    /* TEST MODE: Read sensors every 2 seconds */

    while (1) {

        Serial_Monitoring_Run();

        k_sleep(K_SECONDS(0.5));
    }

    return 0;
}