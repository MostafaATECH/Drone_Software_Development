
/* Receive GPS text over UART and publish the latest parsed GGA sentence. */
#include "Drone_Hardware/GPS.h"
#include "Management/Sensor_Data.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#include <errno.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

/* Configuration */
#define GPS_BUFFER_SIZE          512 // I keep incoming bytes here until the GPS thread reads them.
#define GPS_LINE_SIZE            128 // I leave room for one GGA sentence and its ending null character.
#define GPS_THREAD_STACK_SIZE    1536 // Stack budget for NMEA parsing and numeric conversion.
#define GPS_THREAD_PRIORITY      5 // I let GPS work run before the main thread, which uses priority 10.

/* UART */
static const struct device *gps_uart;
/* Temporary byte storage between the UART interrupt and the parser thread. */
RING_BUF_DECLARE( gps_rx_buffer, GPS_BUFFER_SIZE );
K_SEM_DEFINE(gps_rx_ready, 0, 1);

static char gps_line[ GPS_LINE_SIZE ];
static size_t gps_line_index = 0;
static uint32_t gps_update_counter = 0;

/* Shared GPS data */
static struct GPS_Data gps_data;
static bool gps_data_received = false;
static bool gps_initialized = false;
static bool gps_thread_started = false;

/* Prevent a reader from copying the GPS structure while it is being replaced. */
K_MUTEX_DEFINE( gps_data_mutex );

/* GPS thread */
K_THREAD_STACK_DEFINE( gps_thread_stack, GPS_THREAD_STACK_SIZE );
static struct k_thread gps_thread_data;

/* Parse buffered bytes in a thread, keeping the interrupt callback short. */
static void GPS_Thread( void *arg1, void *arg2, void *arg3 )
{
    ARG_UNUSED( arg1 );
    ARG_UNUSED( arg2 );
    ARG_UNUSED( arg3 );

    struct GPS_Data data;

    /* Sleep through UART gaps and partial sentences until the callback signals work. */
    while ( 1 ) {
        k_sem_take(&gps_rx_ready, K_FOREVER);
        GPS_Read( &data );
    }
}

/* Coordinate conversion to degrees and minutes*/
/* Convert NMEA degrees/minutes (for example 4030.0) to decimal degrees (40.5). */
static bool GPS_ConvertCoordinate(const char *coordinate, const char *direction,
                                  bool latitude, double *result)
{
    const size_t degree_digits = latitude ? 2 : 3;
    const int limit = latitude ? 90 : 180;
    const char positive = latitude ? 'N' : 'E';
    const char negative = latitude ? 'S' : 'W';
    if (strlen(direction) != 1 || (*direction != positive && *direction != negative)) {
        return false;
    }

    size_t digits = strspn(coordinate, "0123456789");
    if (digits != degree_digits + 2) {
        return false;
    }
    const char *fraction = coordinate + digits;
    if (*fraction && (*fraction != '.' || !fraction[1] ||
                      fraction[1 + strspn(fraction + 1, "0123456789")] != '\0')) {
        return false;
    }

    int degrees = 0;
    for (size_t i = 0; i < degree_digits; ++i) {
        degrees = degrees * 10 + (coordinate[i] - '0');
    }
    double minutes = strtod(coordinate + degree_digits, NULL);
    if (minutes >= 60.0 || degrees > limit || (degrees == limit && minutes != 0.0)) {
        return false;
    }
    *result = (degrees + minutes / 60.0) * (*direction == negative ? -1.0 : 1.0);
    return true;
}

/* NMEA GGA dataframe parser */
static int GPS_ParseGGA( char *line, struct GPS_Data *data )
{
    char *checksum = strchr(line, '*');
    if (*line != '$' || checksum == NULL || strlen(checksum + 1) != 2 ||
        !isxdigit((unsigned char)checksum[1]) || !isxdigit((unsigned char)checksum[2])) {
        return -EINVAL;
    }
    uint8_t actual = 0;
    for (const char *c = line + 1; c < checksum; ++c) {
        actual ^= (uint8_t)*c;
    }
    if (actual != strtoul(checksum + 1, NULL, 16)) {
        return -EINVAL;
    }
    *checksum = '\0';
    char *fields[ 15 ] = { 0 };
    int field_count = 0;
    char *p = line;

    /* Split on commas without losing empty fields, which matter in NMEA. */
    while ( field_count < 15 ) {
        fields[ field_count++ ] = p;
        char *comma = strchr( p, ',' );

        if ( comma == NULL ) {
            break;
        }

        /* End this field, then move to the first character of the next one. */
        *comma = '\0';
        p = comma + 1;
    }

    if ( field_count < 10 ) {
        return -EINVAL;
    }

    size_t id_length = strlen( fields[ 0 ] );

    if ( id_length < 4 || strcmp( fields[ 0 ] + id_length - 3, "GGA" ) != 0 ) {
        return -EINVAL;
    }

    /* NMEA UTC uses two digits per field, optionally followed by fractional seconds. */
    const char *utc = fields[1];
    if (strspn(utc, "0123456789") == 6 && (utc[6] == '\0' || utc[6] == '.')) {
        int hours = 10 * (utc[0] - '0') + (utc[1] - '0');
        int minutes = 10 * (utc[2] - '0') + (utc[3] - '0');
        int seconds = 10 * (utc[4] - '0') + (utc[5] - '0');
        if (hours < 24 && minutes < 60 && seconds <= 60) {
            data->hours = hours;
            data->minutes = minutes;
            data->seconds = seconds;
        }
    }

    /* Fix quality and satellites */
    if (strlen(fields[6]) != 1 || !isdigit((unsigned char)fields[6][0])) {
        return -EINVAL;
    }
    data->fix = fields[6][0] != '0';
    if (!data->fix) {
        return 0;
    }
    if (!GPS_ConvertCoordinate(fields[2], fields[3], true, &data->latitude) ||
        !GPS_ConvertCoordinate(fields[4], fields[5], false, &data->longitude)) {
        return -EINVAL;
    }
    data->satellites = atoi( fields[ 7 ] );

    /* Altitude */
    char *end;
    data->altitude = strtod(fields[9], &end);
    if (end == fields[9] || *end != '\0' || !isfinite(data->altitude)) {
        return -EINVAL;
    }
    data->valid = data->fix;

    return 0;
}

/* UART interrupt callback */
/* Interrupt callback: move received bytes into the buffer, without parsing or printing. */
static void GPS_UART_Callback( const struct device *dev, void *user_data )
{
    uint8_t buffer[ 32 ];
    bool parser_ready = false;
    ARG_UNUSED( user_data );

    uart_irq_update( dev );

    /* Drain the UART's available bytes in small blocks. */
    while ( uart_irq_rx_ready( dev ) ) {
        int received = uart_fifo_read( dev, buffer, sizeof( buffer ) );

        if ( received <= 0 ) {
            break;
        }

        ring_buf_put( &gps_rx_buffer, buffer, received );
        /* Drain long or unterminated input before the ring can fill. */
        if (memchr(buffer, '\n', received) != NULL ||
            ring_buf_size_get(&gps_rx_buffer) >= GPS_BUFFER_SIZE / 2) {
            parser_ready = true;
        }
    }
    if (parser_ready) {
        k_sem_give(&gps_rx_ready);
    }
}

/* GPS initialization */
int GPS_Init( void )
{
    gps_uart = DEVICE_DT_GET( DT_ALIAS( gps_uart ) );

    if ( !device_is_ready( gps_uart ) ) {
        return -ENODEV;
    }

    /* Clear old samples and any partly received sentence before enabling RX. */
    memset( &gps_data, 0, sizeof( gps_data ) );
    gps_line_index = 0;
    gps_data_received = false;
    gps_update_counter = 0;
    ring_buf_reset( &gps_rx_buffer );

    int ret = uart_irq_callback_user_data_set( gps_uart, GPS_UART_Callback, NULL );

    if ( ret < 0 ) {
        return ret;
    }

    uart_irq_rx_enable( gps_uart );
    gps_initialized = true;

    return 0;
}

/* Start GPS thread */
/* Start one parser thread; a second start returns -EALREADY. */
int GPS_StartThread( void )
{
    if ( !gps_initialized ) {
        return -EACCES;
    }

    if ( gps_thread_started ) {
        return -EALREADY;
    }

    k_thread_create( &gps_thread_data, gps_thread_stack, K_THREAD_STACK_SIZEOF( gps_thread_stack ), GPS_Thread, NULL, NULL, NULL, GPS_THREAD_PRIORITY, 0, K_NO_WAIT );

    gps_thread_started = true;

    return 0;
}

/* Process received GPS data */
/* Consume buffered bytes and assemble complete newline-terminated sentences. */
int GPS_Read( struct GPS_Data *data )
{
    if ( data == NULL ) {
        return -EINVAL;
    }

    uint8_t c;

    /* Read one byte at a time until the interrupt's buffer is empty. */
    while ( ring_buf_get( &gps_rx_buffer, &c, 1 ) == 1 ) {
        if ( c == '\n' ) {
            gps_line[ gps_line_index ] = '\0';

            if ( gps_line_index > 0 ) {
                /* Parsing replaces commas, so work on a separate copy. */
                char line_copy[ GPS_LINE_SIZE ];
                memcpy( line_copy, gps_line, gps_line_index + 1 );

                struct GPS_Data parsed_data = { 0 };

                if ( GPS_ParseGGA( line_copy, &parsed_data ) == 0 ) {
                    k_mutex_lock( &gps_data_mutex, K_FOREVER );
                    /* A new ID lets GPS_Processing ignore repeated copies of one sentence. */
                    parsed_data.update_id = ++gps_update_counter;
                    gps_data = parsed_data;
                    gps_data_received = true;
                    k_mutex_unlock( &gps_data_mutex );
                    Sensor_Data_NotifyGPS();
                }
            }

            gps_line_index = 0;
        }
        else if ( c != '\r' ) {
            if ( gps_line_index < GPS_LINE_SIZE - 1 ) {
                gps_line[ gps_line_index++ ] = ( char )c;
            }
            else {
                /* Discard an overlong line instead of writing beyond the array. */
                gps_line_index = 0;
            }
        }
    }

    return GPS_GetData( data );
}

/*
 * Copy the latest parsed sentence. -EAGAIN means none has arrived yet.
 * A sentence without a fix still returns 0; check data->fix separately.
 * This getter does not yet check how old the stored sentence is.
 */
/* Get latest GPS data */
int GPS_GetData( struct GPS_Data *data )
{
    if ( data == NULL ) {
        return -EINVAL;
    }

    k_mutex_lock( &gps_data_mutex, K_FOREVER );
    *data = gps_data;
    bool received = gps_data_received;
    k_mutex_unlock( &gps_data_mutex );

    if ( received ) {
        return 0;
    }

    return -EAGAIN;
}
