#include "udp_io.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <errno.h>
#include <stdlib.h>
#include <time.h>
#include "timing.h"
#include "app_config.h" /* [Critical] Required to access the sys_config structure */

/*
 * Helper function: Populate a sockaddr_in structure.
 * Converts string IP (e.g., "192.168.1.1") to network address format.
 */
static void set_addr(struct sockaddr_in *a, const char *ip, int port) {
    memset(a, 0, sizeof(*a));
    a->sin_family = AF_INET;
    a->sin_addr.s_addr = inet_addr(ip);
    a->sin_port = htons((uint16_t)port);
}

/*
 * Initialize UDP sockets for communication.
 * Creates two sockets: one for receiving (RX) and one for sending (TX).
 */
int udp_io_init(UdpIo *io) {
    memset(io, 0, sizeof(*io));

    /* 1. Create TX Socket (for sending telemetry to PC) */
    io->sock_tx = socket(AF_INET, SOCK_DGRAM, 0);
    if (io->sock_tx < 0) {
        printf("[UDP] Failed to create TX socket\n");
        return -1;
    }

    /* 2. Create RX Socket (for receiving parameters from PC) */
    io->sock_rx = socket(AF_INET, SOCK_DGRAM, 0);
    if (io->sock_rx < 0) {
        printf("[UDP] Failed to create RX socket\n");
        close(io->sock_tx);
        return -1;
    }

    /* -------------------------------------------------------------------------
     * [CONFIGURATION LOAD]
     * Instead of using hardcoded macros, we now use the IP and Port settings
     * loaded from 'config.txt' into the 'sys_config' structure.
     * ------------------------------------------------------------------------- */
    printf("[UDP] Configuring Network: Listen=%s:%d, SendTo=%s:%d\n",
           sys_config.server_listen_ip, sys_config.server_listen_port,
           sys_config.server_send_ip, sys_config.server_send_port);

    set_addr(&io->addr_rx, sys_config.server_listen_ip, sys_config.server_listen_port);
    set_addr(&io->addr_tx, sys_config.server_send_ip, sys_config.server_send_port);

    /* 3. Bind RX Socket to the local IP/Port to listen for incoming packets */
    if (bind(io->sock_rx, (const struct sockaddr *)&io->addr_rx, sizeof(io->addr_rx)) < 0) {
        printf("[UDP] Bind failed (%s)\n", strerror(errno));
        close(io->sock_tx);
        close(io->sock_rx);
        return -1;
    }

    /* 4. Connect TX Socket to the remote destination (PC)
     * (UDP 'connect' just sets the default destination address) */
    if (connect(io->sock_tx, (const struct sockaddr *)&io->addr_tx, sizeof(io->addr_tx)) < 0) {
        printf("[UDP] Connect failed (%s)\n", strerror(errno));
        close(io->sock_tx);
        close(io->sock_rx);
        return -1;
    }

    /* Initialize file descriptor set for non-blocking 'select' check later */
    FD_ZERO(&io->rx_fds);
    FD_SET(io->sock_rx, &io->rx_fds);

    return 0;
}

/*
 * Close sockets and cleanup resources.
 */
void udp_io_close(UdpIo *io) {
    if (io->sock_tx > 0) close(io->sock_tx);
    if (io->sock_rx > 0) close(io->sock_rx);
    io->sock_tx = -1;
    io->sock_rx = -1;
}

/*
 * Helper: Parse comma-separated values (CSV) string into a double array.
 * Expects exactly PY_PACKET_N values.
 */
static int parse_csv20(const char *s, double out[PY_PACKET_N]) {
    char *endp = NULL;
    const char *p = s;
    int i;

    /* Zero out the buffer first */
    for (i = 0; i < PY_PACKET_N; i++) out[i] = 0.0;

    for (i = 0; i < PY_PACKET_N; i++) {
        out[i] = strtod(p, &endp);

        /* If no conversion was performed, something is wrong */
        if (endp == p) {
            return 0;
        }
        /* End of string reached before parsing all values */
        if (*endp == '\0') {
            return 1;
        }
        p = endp + 1; /* Skip the comma */
    }
    return 1;
}

/*
 * Check for incoming UDP packets non-blockingly.
 * If a packet is received, parse it and update AppParams.
 */
int udp_io_try_recv_params(UdpIo *io, ControlParams *p, double raw[PY_PACKET_N]) {
    fd_set fds;
    struct timeval tv;
    ssize_t nread;

    /* Set timeout to 0 for non-blocking check */
    tv.tv_sec = 0;
    tv.tv_usec = 0;

    memcpy(&fds, &io->rx_fds, sizeof(fd_set));

    /* Check if data is available */
    if (select(io->sock_rx + 1, &fds, NULL, NULL, &tv) <= 0) {
        return 0; /* No data */
    }

    /* Receive data */
    nread = recv(io->sock_rx, io->buf_in, SEND_SIZE_MAX - 1, 0);
    if (nread <= 0) {
        return 0;
    }
    io->buf_in[nread] = '\0'; /* Null-terminate string */

    /* Parse CSV data */
    if (!parse_csv20(io->buf_in, raw)) {
        return 0; /* Parse failed */
    }

    /* Map raw array to AppParams structure */
    p->K11 = raw[1];
    p->K12 = raw[2];
    p->K21 = raw[3];
    p->K22 = raw[4];
    p->B11 = raw[5];
    p->B12 = raw[6];
    p->B21 = raw[7];
    p->B22 = raw[8];
    p->target_x = raw[9];
    p->target_y = raw[10];
    p->reward_for_mouse = raw[11];
    p->channel_start_x = raw[12];
    p->channel_start_y = raw[13];
    p->channel_end_x = raw[14];
    p->channel_end_y = raw[15];
    p->applied_field = (int)raw[16];
    p->start_signal = raw[17];
    p->end_signal = raw[18];
    p->Saturated_switch = (int)raw[19];
    p->K_base = raw[20];
    p->B_base = raw[21];
    p->start_x = raw[22];
    p->start_y = raw[23];
    p->reward_switch = raw[24];

    return 1; /* Success */
}

/*
 * Send telemetry data back to the PC via UDP.
 */
void udp_io_send_telemetry(UdpIo *io,
                           int loop_count,
                           double timestamp,
                           double pos_x, double pos_y,
                           double vel_x, double vel_y,
                           double fx, double fy,
                           double sensor_fx, double sensor_fy,
                           double upper_deg, double lower_deg)
{
    int n;

    /* * [DYNAMIC DIVIDER]
     * Check if it is time to send telemetry based on the config.
     * Replaces the old 'TX_DIV' macro.
     */
    if ((loop_count % sys_config.tx_div) != 0) {
        return;
    }


    /* Format string as CSV */
    n = snprintf(io->buf_out, SEND_SIZE_MAX,
                 "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,",
                 timestamp,            /* Placeholder */
                 pos_x, pos_y,
                 vel_x, vel_y,
                 fx, fy,
                 sensor_fx, sensor_fy,
                 upper_deg, lower_deg,
                 0.0, 0.0);      /* Placeholders */

    if (n <= 0) return;
    if (n >= SEND_SIZE_MAX) n = SEND_SIZE_MAX - 1;

    /* Send packet */
    (void)send(io->sock_tx, io->buf_out, (size_t)n, 0);
}
