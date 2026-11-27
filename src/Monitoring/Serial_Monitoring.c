/* Human-readable reports for TEST and NORMAL; not used by SIMU. */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Management/IMU_Processing.h"
#include "Management/Mean_Data_Analysis.h"
#include "Management/Drone_Status.h"
#include "Management/Modes.h"
#include "Management/Sensor_Data.h"

#include "Monitoring/Serial_Monitoring.h"

/* Print one report. Modes chooses the interval and updates data separately. */
void Serial_Monitoring_Run(void)
{
    struct Sensor_Data readings;
    /* Take one copy instead of triggering more physical sensor measurements. */
    Sensor_Data_GetSnapshot(&readings);
    struct GPS_Data gps = readings.gps;
    struct IMU_Data imu = readings.imu;
    struct LDR_Data ldr = readings.ldr;
    struct TH_Data th = readings.th;

    printk("\nMode: %s | Drone status: %s\n",
           Modes_Get() == MODE_TEST ? "TEST" : "NORMAL",
           Drone_Status_GetName());

    /* GPS */
       
    printk("\n");
    printk("====================================\n");
    printk("             GPS STATUS\n");
    printk("====================================\n");

    if ( readings.gps_ret == 0 ) {
        /* Receiving GPS sentences does not necessarily mean a position fix exists. */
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

    /* Show the same processed GPS values that SIMU sends. */
    if (readings.gps_ret == 0 && gps.fix && readings.position_ret == 0) {
        struct GPS_ProcessedData position = readings.gps_processed;
        printk("Local position (m), X East / Y North / Z Up:\n");
        printk("X: %.2f Y: %.2f Z: %.2f\n",
               (double)position.x, (double)position.y, (double)position.z);
        printk("Velocity (m/s): VX: %.2f VY: %.2f VZ: %.2f\n",
               (double)position.vx, (double)position.vy, (double)position.vz);
    }
    else {
        printk("Local position/velocity: waiting for a valid GPS fix\n");
    }

    /* IMU */
    /* Only use a sensor's values as valid when its latest return code is zero. */
    if (readings.imu_ret == 0) {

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
    if (readings.ldr_ret == 0) {

        printk("\n[LDR]\n");

        printk("ADC raw: %d\n", ldr.raw);
        printk("Voltage: %d mV\n", ldr.millivolts);

        if (ldr.light_percentage >= 0.0f) {
            printk("Light: %.1f %%\n", (double)ldr.light_percentage);

        }
        else {
            printk("Light: Not calibrated\n");
        }
    }
    else {
        printk("[LDR] Reading error\n");
    }

    /* Temperature and humidity */
    /* Temperature is in Celsius; humidity is relative humidity in percent. */
    if (readings.th_ret == 0) {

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
