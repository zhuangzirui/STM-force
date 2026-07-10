#ifndef UDP_IO_H
#define UDP_IO_H

#include <stdint.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>

#include "app_config.h"
#include "control_params.h"

typedef struct {
    int sock_tx;
    int sock_rx;
    struct sockaddr_in addr_tx;
    struct sockaddr_in addr_rx;
    fd_set rx_fds;

    char buf_in[SEND_SIZE_MAX];
    char buf_out[SEND_SIZE_MAX];

    uint64_t last_rx_abs_ns;
} UdpIo;

int udp_io_init(UdpIo *io);
void udp_io_close(UdpIo *io);

/*
 * Try receive one CSV packet and update AppParams.
 * Returns 1 if packet received and parsed, 0 otherwise.
 */
int udp_io_try_recv_params(UdpIo *io, ControlParams *p, double raw[PY_PACKET_N]);

/* Send telemetry (CSV) every TX_DIV loops */
void udp_io_send_telemetry(UdpIo *io,
                           int loop_count,
                           double timestamp,
                           double pos_x, double pos_y,
                           double vel_x, double vel_y,
                           double fx, double fy,
                           double sensor_fx, double sensor_fy,
                           double upper_deg, double lower_deg);

#endif /* UDP_IO_H */
