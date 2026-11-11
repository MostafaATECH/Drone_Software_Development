
#include "Drone_Hardware/GPS.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

/* Configuration */
#define GPS_BUFFER_SIZE 512
#define GPS_LINE_SIZE   128

/* UART device */
static const struct device *gps_uart;

/* UART reception buffer */
RING_BUF_DECLARE(gps_rx_buffer, GPS_BUFFER_SIZE);

/* NMEA sentence buffer */
static char gps_line[GPS_LINE_SIZE];
static size_t gps_line_index = 0;

/* Last GPS data */
static struct GPS_Data gps_data;

/* Indicates whether at least one GGA sentence was received */
static bool gps_data_received = false;


/* Convert NMEA coordinates to decimal degrees */
static double GPS_ConvertCoordinate(
    const char *coordinate,
    const char *direction)
{
    if (coordinate == NULL ||
        direction == NULL ||
        coordinate[0] == '\0') {
        return 0.0;
    }

    double raw = strtod(coordinate, NULL);

    int degrees = (int)(raw / 100.0);

    double minutes = raw - (degrees * 100.0);

    double result =
        (double)degrees + minutes / 60.0;

    if (direction[0] == 'S' ||
        direction[0] == 'W') {
        result = -result;
    }

    return result;
}


/* Process a NMEA GGA sentence */
static int GPS_ParseGGA(
    char *line,
    struct GPS_Data *data)
{
    char *fields[15] = {0};

    int field_count = 0;

    char *p = line;

    /* Split sentence preserving empty fields */
    while (field_count < 15) {

        fields[field_count++] = p;

        char *comma = strchr(p, ',');

        if (comma == NULL) {
            break;
        }

        *comma = '\0';

        p = comma + 1;
    }

    if (field_count < 10) {
        return -EINVAL;
    }

    /* Check NMEA sentence identifier */
    size_t id_length = strlen(fields[0]);

    if (id_length < 4 ||
        strcmp(fields[0] + id_length - 3, "GGA") != 0) {
        return -EINVAL;
    }

    /* UTC time */
    if (strlen(fields[1]) >= 6) {

        data->hours = atoi(fields[1]);

        data->minutes = atoi(fields[1] + 2);

        data->seconds = atoi(fields[1] + 4);
    }

    /* Latitude */
    data->latitude =
        GPS_ConvertCoordinate(fields[2], fields[3]);

    /* Longitude */
    data->longitude =
        GPS_ConvertCoordinate(fields[4], fields[5]);

    /* Fix quality */
    data->fix = (atoi(fields[6]) > 0);

    /* Number of satellites */
    data->satellites = atoi(fields[7]);

    /* Altitude in meters */
    data->altitude = strtof(fields[9], NULL);

    data->valid = data->fix;

    return 0;
}


/* UART reception callback */
static void GPS_UART_Callback(
    const struct device *dev,
    void *user_data)
{
    uint8_t buffer[32];

    ARG_UNUSED(user_data);

    uart_irq_update(dev);

    while (uart_irq_rx_ready(dev)) {

        int received = uart_fifo_read(
            dev,
            buffer,
            sizeof(buffer));

        if (received <= 0) {
            break;
        }

        ring_buf_put(
            &gps_rx_buffer,
            buffer,
            received);
    }
}


/* Initialize GPS module */
int GPS_Init(void)
{
    gps_uart = DEVICE_DT_GET(DT_ALIAS(gps_uart));

    if (!device_is_ready(gps_uart)) {
        return -ENODEV;
    }

    memset(&gps_data, 0, sizeof(gps_data));

    gps_line_index = 0;

    gps_data_received = false;

    ring_buf_reset(&gps_rx_buffer);

    int ret = uart_irq_callback_user_data_set(
        gps_uart,
        GPS_UART_Callback,
        NULL);

    if (ret < 0) {
        return ret;
    }

    uart_irq_rx_enable(gps_uart);

    return 0;
}


/* Read and process GPS data */
int GPS_Read(struct GPS_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    uint8_t c;

    /* Process received UART bytes */
    while (ring_buf_get(&gps_rx_buffer, &c, 1) == 1) {

        if (c == '\n') {

            gps_line[gps_line_index] = '\0';

            if (gps_line_index > 0) {

                char line_copy[GPS_LINE_SIZE];

                memcpy(
                    line_copy,
                    gps_line,
                    gps_line_index + 1);

                if (GPS_ParseGGA(
                        line_copy,
                        &gps_data) == 0) {

                    gps_data_received = true;
                }
            }

            gps_line_index = 0;
        }

        else if (c != '\r') {

            if (gps_line_index < GPS_LINE_SIZE - 1) {

                gps_line[gps_line_index++] = (char)c;
            }

            else {

                /* Discard incomplete/oversized sentence */
                gps_line_index = 0;
            }
        }
    }

    /* Return latest available GPS data */
    *data = gps_data;

    if (gps_data_received) {
        return 0;
    }

    return -EAGAIN;
}
