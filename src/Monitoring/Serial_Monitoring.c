#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Monitoring/Serial_Monitoring.h"

void Serial_Monitoring_Run(void)
{
    struct GPS_Data gps;
    struct IMU_Data imu;
    struct LDR_Data ldr;
    struct TH_Data th;

    printk("\n");
    printk("====================================\n");
    printk("          DRONE TELEMETRY\n");
    printk("====================================\n");

    /* GPS */
    if (GPS_Read(&gps) == 0) {

        if (gps.fix) {

            printk("\n[GPS]\n");

            printk("Latitude: %.6f\n", gps.latitude);
            printk("Longitude: %.6f\n", gps.longitude);
            printk("Altitude: %.2f m\n", (double)gps.altitude);

            printk("Satellites: %d\n", gps.satellites);

            printk("UTC: %02d:%02d:%02d\n",
                   gps.hours,
                   gps.minutes,
                   gps.seconds);
        }
        else {
            printk("[GPS] No position fix. Satellites: %d\n",
                   gps.satellites);
        }
    }
    else {
        printk("[GPS] Waiting for NMEA data\n");
    }

    /* IMU */
    if (IMU_Read(&imu) == 0) {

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
            printk("Light: %.1f %%\n",
                   (double)ldr.light_percentage);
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
    }
    else {
        printk("[ENVIRONMENT] Reading error\n");
    }

    printk("\n====================================\n");
}