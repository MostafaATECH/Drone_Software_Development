/* Build one simulator frame from cached readings; Modes controls the 10 Hz timing. */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Management/IMU_Processing.h"
#include "Management/GPS_Processing.h"
#include "Management/Mean_Data_Analysis.h"
#include "Management/Drone_Status.h"
#include "Management/Sensor_Data.h"

#include "Monitoring/Data_sending.h"

#include <string.h>
#include <zephyr/drivers/uart.h>

// $SIMU1,SEQ,TMS,GF,SAT,LAT,LON,ALT,X,Y,Z,VX,VY,VZ,ROLL,PITCH,YAW,AX,AY,AZ,GX,GY,GZ,LIGHT,TEMP,HUM,STATE,FLAGS*CS\r\n
// $SIMU1 ddddd dddddddddd  d   dd   sDD.dddddd sDDD.dddddd sIIIII.d sIIII.dd sIIII.dd sIIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd DDD.d  sDDD.d DDD.d Fixed enum  HHHH   HH  \r\n
// $SIMU1 (Seq)   (TMS)    (GF)(SAT)   (LAT)      (LON)      (ALT)     (X)       (Y)      (Z)     (VX)   (VY)     (VZ)   (ROLL) (PITCH)  (YAW)   (AX)    (AY)    (AZ)     (GX)    (GY)   (GZ)  (LIGHT) (TEMP) (HUM) (STATE)    (FLAGS) CS  \r\n

/* No human-readable messages belong here because this runs in SIMU mode. */
void Data_Sending_Run(void)
{
    SIMU_Data data = {0};
    /* Acquisition runs separately; this function only formats a report. */
    struct Sensor_Data readings;
    Sensor_Data_GetSnapshot(&readings);
    struct GPS_Data gps = readings.gps;
    struct IMU_Data imu = readings.imu;
    struct LDR_Data ldr = readings.ldr;
    struct TH_Data th = readings.th;
    int gps_ret = readings.gps_ret;
    int imu_ret = readings.imu_ret;
    int ldr_ret = readings.ldr_ret;
    int th_ret = readings.th_ret;

    /* Static keeps the count between calls. A uint16_t wraps after 65535. */
    static uint16_t sequence = 0;

    data.sequence = sequence++; // SEQ, dont need to check for overflow, it will wrap around automatically UINT16 = 65535

    data.timestamp = k_uptime_get_32(); // TMS

    if ( gps_ret == 0 ) {
        data.gps_fix = gps.fix;           // GF
        data.satellites = gps.satellites; // SAT
        data.latitude = gps.latitude;     // LAT
        data.longitude = gps.longitude;   // LON
        data.altitude = gps.altitude;     // ALT
    } else {
        data.gps_fix = 0;        // GF
        data.satellites = 0;     // SAT
        data.latitude = 0.0;     // LAT
        data.longitude = 0.0;    // LON
        data.altitude = 0.0;     // ALT
    }

    /* Sensor_Data refreshes the GPS position independently of reporting. */
    struct GPS_ProcessedData gps_processed = readings.gps_processed;
    int position_ret = readings.position_ret;

    /* Only publish local coordinates when both the GPS fix and processing are valid. */
    if (gps_ret == 0 && gps.fix && position_ret == 0) {
        data.x = gps_processed.x; // X
        data.y = gps_processed.y; // Y
        data.z = gps_processed.z; // Z

        data.vx = gps_processed.vx; // VX
        data.vy = gps_processed.vy; // VY
        data.vz = gps_processed.vz; // VZ
    }else {
        data.x = 0.0f;
        data.y = 0.0f;
        data.z = 0.0f;

        data.vx = 0.0f;
        data.vy = 0.0f;
        data.vz = 0.0f;
    }

    if (imu_ret == 0){
        data.roll = imu.roll; // ROLL
        data.pitch = imu.pitch; // PITCH
        data.yaw = imu.yaw; // YAW

        data.ax = imu.accel_x; // AX
        data.ay = imu.accel_y; // AY
        data.az = imu.accel_z; // AZ

        data.gx = imu.gyro_x; // GX
        data.gy = imu.gyro_y; // GY
        data.gz = imu.gyro_z; // GZ
    } else {
        data.roll = 0.0f; // ROLL
        data.pitch = 0.0f; // PITCH
        data.yaw = 0.0f; // YAW

        data.ax = 0.0f; // AX
        data.ay = 0.0f; // AY
        data.az = 0.0f; // AZ

        data.gx = 0.0f; // GX
        data.gy = 0.0f; // GY
        data.gz = 0.0f; // GZ
    }

    if ( ldr_ret == 0 ) {
        data.light = ldr.light_percentage; // LIGHT
    }

    /* Cached TH values may repeat; their error flag still tells us if the last read failed. */
    data.temperature = th.temperature; // TEMP
    data.humidity = th.humidity;       // HUM

    /* Underscores pad the state to the protocol's fixed eight characters. */
    switch (Drone_Status_Get()) {
    case DRONE_FLYING:
        strcpy(data.state, "FLYING__");
        break;

    case DRONE_PROBLEM:
        strcpy(data.state, "PROBLEM_");
        break;

    default:
        strcpy(data.state, "IDLE____");
        break;
    }

    /* The GPS flag also covers unavailable local position/velocity data. */
    int frame_gps_ret = gps_ret != 0 ? gps_ret : position_ret;
    data.flags = CalculateFlags( frame_gps_ret, imu_ret, ldr_ret, th_ret, data.gps_fix ); // FLAGS

    /* 221 transmitted characters plus one final C string terminator. */
    char frame[222];

    int frame_length = CreateFrame( &data, frame, sizeof(frame) );

    if ( frame_length == 221 ) {
        /* Raw UART preserves exactly one CRLF; printk adds another CR. */
        const struct device *console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
        if (device_is_ready(console)) {
            /* Send the finished frame byte by byte, including its one CRLF ending. */
            for (int i = 0; i < frame_length; i++) {
                uart_poll_out(console, frame[i]);
            }
        }
    }  
}

/* Each bit reports one data-validity condition; it is separate from drone state. */
uint16_t CalculateFlags( int gps_ret, int imu_ret, int ldr_ret, int th_ret, uint8_t gps_fix ){
    uint16_t flags = 0;

    /* |= sets a bit without clearing any flags already set. */
    /* Bit 0: IMU invalid or communication error */
    if ( imu_ret != 0 ) {
        flags |= 0x0001;
    }

    /* Bit 1: GPS invalid or no fix */
    if ( gps_ret != 0 || gps_fix == 0 ) {
        flags |= 0x0002;
    }

    /* Bit 2: LDR invalid or communication error */
    if ( ldr_ret != 0 ) {
        flags |= 0x0004;
    }

    /* Bit 3: Temperature/Humidity invalid or communication error */
    if ( th_ret != 0 ) {
        flags |= 0x0008;
    }

    return flags;
}

/* Combine the body bytes using XOR so the receiver can check the same result. */
static uint8_t CalculateChecksum(const char *data)
{
    uint8_t checksum = 0;

    /* Stop at the C string terminator, which is not part of the checksum. */
    while (*data != '\0')
    {
        checksum ^= (uint8_t)*data;
        data++;
    }

    return checksum;
}

/* Format fields in protocol order, then append the checksum and CRLF. */
int CreateFrame( const SIMU_Data *data, char *frame, size_t frame_size ){
    int length;
    uint8_t checksum;

    if ( data == NULL || frame == NULL || frame_size < 222 ) {
        return -1;
    }

    /*
     * snprintf limits buffer writes. Widths set padding, and .1/.2/.6 set decimals.
     * Widths are minimums: an oversized value can make the length check fail.
     */
    length = snprintf( frame, frame_size,
        "$SIMU1,%05u,%010u,%1u,%02u,%+010.6f,%+011.6f,%+08.1f,"
        "%+08.2f,%+08.2f,%+08.2f,%+07.2f,%+07.2f,%+07.2f,"
        "%+07.2f,%+07.2f,%+07.2f,%+07.2f,%+07.2f,%+07.2f,"
        "%+07.1f,%+07.1f,%+07.1f,%05.1f,%+06.1f,%05.1f,%s,%04X",
        (unsigned int)data->sequence,
        (unsigned int)data->timestamp,
        (unsigned int)data->gps_fix,
        (unsigned int)data->satellites,
        (double)data->latitude,
        (double)data->longitude,
        (double)data->altitude,
        (double)data->x,
        (double)data->y,
        (double)data->z,
        (double)data->vx,
        (double)data->vy,
        (double)data->vz,
        (double)data->roll,
        (double)data->pitch,
        (double)data->yaw,
        (double)data->ax,
        (double)data->ay,
        (double)data->az,
        (double)data->gx,
        (double)data->gy,
        (double)data->gz,
        (double)data->light,
        (double)data->temperature,
        (double)data->humidity,
        data->state,
        (unsigned int)data->flags
    );

    if (length != 216) {
        return -1;
    }

    /* Calculate XOR checksum from after '$' to the end of FLAGS */
    /* Exclude '$'; the '*' and checksum text have not been appended yet. */
    checksum = CalculateChecksum( &frame[1] );

    /* Append checksum and CRLF */
    int suffix_length = snprintf( &frame[length], frame_size - length, "*%02X\r\n", checksum );

    /* The suffix is '*' + two hexadecimal digits + carriage return + newline. */
    if (suffix_length != 5) {
     return -1;
    }

    length += suffix_length;

    if (length != 221) {
        return -1;
    }

return length;
}
