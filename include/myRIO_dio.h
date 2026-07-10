#ifndef myRIO_DIO_H
#define myRIO_DIO_H

#include <stdint.h>
#include "MyRio.h"
#include "DIO.h"
#include "app_config.h"

typedef struct {
    MyRio_Dio A[DIO_AB_BITS];
    MyRio_Dio B[DIO_AB_BITS];
    MyRio_Dio C[DIO_C_BITS];
    NiFpga_Bool dioA[DIO_AB_BITS];
    NiFpga_Bool dioB[DIO_AB_BITS];
    NiFpga_Bool dioC[DIO_C_BITS];
} myRIODio;

/* Initialize DIO register mapping for A/B/C banks */
void myRIO_dio_init_mapping(myRIODio *io);

/*
 * Read encoder bits twice and check consistency.
 * Returns 1 if stable (two reads identical), 0 otherwise.
 * Outputs raw angles in degrees in [0,360) reconstructed from 16-bit absolute code.
 */
int myRIO_dio_read_encoders_stable(myRIODio *io, double *upper_deg, double *lower_deg);

/* Read loop-enable bit (C[5]) */
NiFpga_Bool myRIO_dio_read_loop_enable(myRIODio *io);

/* Write reward and start bits (C[6], C[7]) */
void myRIO_dio_write_reward_start(myRIODio *io, int reward_on);

#endif /* myRIO_DIO_H */
