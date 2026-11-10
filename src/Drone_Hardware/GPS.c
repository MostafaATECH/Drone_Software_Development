
#include "Drone_Hardware/GPS.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/printk.h>

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#define GPS_BUFFER_SIZE 512
#define GPS_LINE_SIZE   128

static const struct device *gps_uart;

RING_BUF_DECLARE(gps_rx_buffer, GPS_BUFFER_SIZE);

static char gps_line[GPS_LINE_SIZE];
static size_t gps_line_index = 0;

static struct GPS_Data gps_data;

/* Convierte coordenadas NMEA a grados decimales */
static double GPS_ConvertCoordinate(const char *coordinate,
                                    const char *direction)
{
    if (coordinate == NULL || direction == NULL ||
        coordinate[0] == '\0') {
        return 0.0;
    }

    double raw = strtod(coordinate, NULL);

    int degrees = (int)(raw / 100.0);
    double minutes = raw - (degrees * 100.0);

    double result = (double)degrees + minutes / 60.0;

    if (direction[0] == 'S' || direction[0] == 'W') {
        result = -result;
    }

    return result;
}

/* Procesa una sentencia NMEA GGA */
static int GPS_ParseGGA(char *line, struct GPS_Data *data)
{
    char *fields[15] = {0};
    char *saveptr;
    char *token;

    int field_count = 0;

    token = strtok_r(line, ",", &saveptr);

    while (token != NULL && field_count < 15) {
        fields[field_count++] = token;
        token = strtok_r(NULL, ",", &saveptr);
    }

    if (field_count < 10) {
        return -EINVAL;
    }

    if (strcmp(fields[0], "$GPGGA") != 0 &&
        strcmp(fields[0], "$GNGGA") != 0) {
        return -EINVAL;
    }

    /* Hora UTC: HHMMSS */
    if (fields[1] != NULL && strlen(fields[1]) >= 6) {
        data->hours = atoi(fields[1]);
        data->minutes = atoi(fields[1] + 2);
        data->seconds = atoi(fields[1] + 4);
    }

    /* Latitud y longitud */
    data->latitude =
        GPS_ConvertCoordinate(fields[2], fields[3]);

    data->longitude =
        GPS_ConvertCoordinate(fields[4], fields[5]);

    /* Calidad del posicionamiento */
    data->fix = (atoi(fields[6]) > 0);

    /* Número de satélites */
    data->satellites = atoi(fields[7]);

    /* Altitud en metros */
    data->altitude = strtof(fields[9], NULL);

    data->valid = data->fix;

    return 0;
}

/* Callback de recepción UART */
static void GPS_UART_Callback(const struct device *dev, void *user_data)
{
    uint8_t buffer[32];

    ARG_UNUSED(user_data);

    uart_irq_update(dev);

    while (uart_irq_rx_ready(dev)) {

        int received = uart_fifo_read(dev, buffer, sizeof(buffer));

        if (received <= 0) {
            break;
        }

        ring_buf_put(&gps_rx_buffer, buffer, received);
    }
}

/* Inicialización del GPS */
int GPS_Init(void)
{
    gps_uart = DEVICE_DT_GET(DT_ALIAS(gps_uart));

    printk("\n[GPS DEBUG] Device: %s\n", gps_uart->name);

    if (!device_is_ready(gps_uart)) {
        printk("[GPS DEBUG] UART not ready\n");
        return -ENODEV;
    }

    printk("[GPS DEBUG] UART ready\n");

    memset(&gps_data, 0, sizeof(gps_data));

    int ret = uart_irq_callback_user_data_set(
        gps_uart, GPS_UART_Callback, NULL);

    printk("[GPS DEBUG] Callback registration: %d\n", ret);

    if (ret < 0) {
        return ret;
    }

    uart_irq_rx_enable(gps_uart);

    printk("[GPS DEBUG] RX interrupt enabled\n");

    return 0;
}
/* Lectura y procesamiento de datos GPS */
int GPS_Read(struct GPS_Data *data)
{
    if (data == NULL) {
        return -EINVAL;
    }

    uint8_t c;
    bool new_data = false;

    while (ring_buf_get(&gps_rx_buffer, &c, 1) == 1) {
printk("%c", c);
        if (c == '\n') {

            gps_line[gps_line_index] = '\0';

            if (gps_line_index > 0) {

                char line_copy[GPS_LINE_SIZE];

                memcpy(line_copy, gps_line, gps_line_index + 1);

                if (GPS_ParseGGA(line_copy, &gps_data) == 0) {
                    new_data = true;
                }
            }

            gps_line_index = 0;
        }
        else if (c != '\r') {

            if (gps_line_index < GPS_LINE_SIZE - 1) {
                gps_line[gps_line_index++] = (char)c;
            }
            else {
                gps_line_index = 0;
            }
        }
    }

    *data = gps_data;

    if (new_data) {
        return 0;
    }

    return -EAGAIN;
}
