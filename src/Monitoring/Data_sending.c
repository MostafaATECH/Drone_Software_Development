#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "Drone_Hardware/GPS.h"
#include "Drone_Hardware/IMU.h"
#include "Drone_Hardware/LDR.h"
#include "Drone_Hardware/T_H.h"

#include "Management/IMU_Processing.h"
#include "Management/GPS_Processing.h"
#include "Management/Mean_Data_Analysis.h"

#include "Monitoring/Data_sending.h"

#define TH_READ_INTERVAL_MS 2000

// $SIMU1,SEQ,TMS,GF,SAT,LAT,LON,ALT,X,Y,Z,VX,VY,VZ,ROLL,PITCH,YAW,AX,AY,AZ,GX,GY,GZ,LIGHT,TEMP,HUM,STATE,FLAGS*CS\r\n
// $SIMU1 ddddd dddddddddd  d   dd   sDD.dddddd sDDD.dddddd sIIIII.d sIIII.dd sIIII.dd sIIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd sIII.dd DDD.d  sDDD.d DDD.d Fixed enum  HHHH   HH  \r\n
// $SIMU1 (Seq)   (TMS)    (GF)(SAT)   (LAT)      (LON)      (ALT)     (X)       (Y)      (Z)     (VX)   (VY)     (VZ)   (ROLL) (PITCH)  (YAW)   (AX)    (AY)    (AZ)     (GX)    (GY)   (GZ)  (LIGHT) (TEMP) (HUM) (STATE)    (FLAGS) CS  \r\n

void Data_Sending_Run(void)
{
    SIMU_Data data = {0};
    struct GPS_Data gps = {0};
    struct IMU_Data imu = {0};
    struct LDR_Data ldr = {0};
    static struct TH_Data th = {0};
    static int th_ret;
    static int64_t last_th_read_ms = -TH_READ_INTERVAL_MS;
    int gps_ret;
    int imu_ret;
    int ldr_ret;
    int gps_processing_ret;
    int position_ret;

    static uint16_t sequence = 0;

    data.sequence = sequence++; // SEQ, dont need to check for overflow, it will wrap around automatically UINT16 = 65535

    data.timestamp = k_uptime_get_32(); // TMS

    gps_ret = GPS_GetData( &gps );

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

    /* Update the position only when a new GPS fix has arrived. */
    gps_processing_ret = GPS_Processing_Update();
    ARG_UNUSED(gps_processing_ret);

    struct GPS_ProcessedData gps_processed = {0};

    position_ret = GPS_Processing_GetData(&gps_processed);

    if (position_ret == 0) {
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

    imu_ret = IMU_Processing_GetData(&imu);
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

    ldr_ret = LDR_Read( &ldr );
    if ( ldr_ret == 0 ) {
        data.light = ldr.light_percentage; // LIGHT
    }

    int64_t current_time_ms = k_uptime_get();

    if ( current_time_ms - last_th_read_ms >= TH_READ_INTERVAL_MS ) {
        last_th_read_ms = current_time_ms;
        th_ret = TH_Read( &th );
    }

    data.temperature = th.temperature; // TEMP
    data.humidity = th.humidity;       // HUM

    data.state[0] = 'I';   //IDLE____ 
    data.state[1] = 'D';   //FLYING__
    data.state[2] = 'L';   //PROBLEM_
    data.state[3] = 'E';   //Table 4 .PDF
    data.state[4] = '_';
    data.state[5] = '_';
    data.state[6] = '_';
    data.state[7] = '_';
    data.state[8] = '\0';

    data.flags = CalculateFlags( gps_ret, imu_ret, ldr_ret, th_ret, data.gps_fix ); // FLAGS

    char frame[222];

    int frame_length = CreateFrame( &data, frame, sizeof(frame) );

    if ( frame_length == 221 ) {
        printk( "%s", frame );  //Print the frame to the COM port
    } else {
        printk( "Error creating SIMU frame\n" );
    }  
}

uint16_t CalculateFlags( int gps_ret, int imu_ret, int ldr_ret, int th_ret, uint8_t gps_fix ){
    uint16_t flags = 0;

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

static uint8_t CalculateChecksum(const char *data)
{
    uint8_t checksum = 0;

    while (*data != '\0')
    {
        checksum ^= (uint8_t)*data;
        data++;
    }

    return checksum;
}

int CreateFrame( const SIMU_Data *data, char *frame, size_t frame_size ){
    int length;
    uint8_t checksum;

    if ( data == NULL || frame == NULL || frame_size < 222 ) {
        return -1;
    }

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
    checksum = CalculateChecksum( &frame[1] );

    /* Append checksum and CRLF */
    int suffix_length = snprintf( &frame[length], frame_size - length, "*%02X\r\n", checksum );

    if (suffix_length != 5) {
     return -1;
    }

    length += suffix_length;

    if (length != 221) {
        return -1;
    }

return length;
}
