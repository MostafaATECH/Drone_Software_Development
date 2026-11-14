#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"

#include "Monitoring/Serial_Monitoring.h"

void Serial_Monitoring_Run(void)
{
    struct GPS_Data gps;
    struct IMU_Data imu;
    struct LDR_Data ldr;
    struct TH_Data th;

    /* GPS */
       
    printk("\n");
    printk("====================================\n");
    printk("             GPS STATUS\n");
    printk("====================================\n");

    if ( GPS_GetData( &gps ) == 0 ) {
        if (gps.fix) {
            printk("  STATUS:       FIX ACQUIRED\n\n");
            printk("  LATITUDE:     %.6f deg\n", gps.latitude);
            printk("  LONGITUDE:    %.6f deg\n", gps.longitude);
            printk("  ALTITUDE:     %.2f m\n", (double)gps.altitude);
            printk("  SATELLITES:   %d\n", gps.satellites);

            printk("  UTC TIME:     %02d:%02d:%02d\n",
                   gps.hours,
                   gps.minutes,
                   gps.seconds);
        }
        else {
            printk("  STATUS:       NO FIX\n\n");
            printk("  LATITUDE:     --.------\n");
            printk("  LONGITUDE:    --.------\n");
            printk("  ALTITUDE:     --.--- m\n");
            printk("  SATELLITES:   %d\n", gps.satellites);
            printk("  UTC TIME:     %02d:%02d:%02d\n",
                   gps.hours,
                   gps.minutes,
                   gps.seconds);
        }
    }
    else {
        printk("  STATUS:       WAITING FOR DATA\n");
        printk("  GPS module has not provided valid data\n");
    }

    printk("====================================\n");

    /* IMU */
    if (IMU_Processing_GetData(&imu) == 0) {

        printk("\n[IMU]\n");

        printk("Acceleration (m/s2):\n");

        printk("X: %.2f Y: %.2f Z: %.2f\n",
               (double)imu.accel_x,
               (double)imu.accel_y,
               (double)imu.accel_z);

        printk("Angular velocity (deg/s):\n");

        printk("X: %.2f Y: %.2f Z: %.2f\n",
               (double)imu.gyro_x,
               (double)imu.gyro_y,
               (double)imu.gyro_z);

        printk("Orientation (degrees):\n");

        printk("Roll: %.2f Pitch: %.2f Yaw: %.2f\n",
               (double)imu.roll,
               (double)imu.pitch,
               (double)imu.yaw);
    }
    else {
        printk("[IMU] Reading error\n");
    }

    /* LDR */
    if (LDR_Read(&ldr) == 0) {

        printk("\n[LDR]\n");

        printk("ADC raw: %d\n", ldr.raw);
        printk("Voltage: %d mV\n", ldr.millivolts);

        if (ldr.light_percentage >= 0.0f) {
            printk("Light: %.1f %%\n", (double)ldr.light_percentage);

            Mean_Data_Analysis_AddLight(&ldr);
        }
        else {
            printk("Light: Not calibrated\n");
        }
    }
    else {
        printk("[LDR] Reading error\n");
    }

    /* Temperature and humidity */
    if (TH_Read(&th) == 0) {

        printk("\n[ENVIRONMENT]\n");

        printk("Temperature: %.2f C\n",
               (double)th.temperature);

        printk("Humidity: %.2f %%\n",
               (double)th.humidity);

        Mean_Data_Analysis_AddEnvironment(&th);
    }
    else {
        printk("[ENVIRONMENT] Reading error\n");
    }

    Mean_Data_Analysis_PrintIfReady();

    printk("\n====================================\n");
}
