#ifndef myRIO_AIO_H
#define myRIO_AIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "MyRio.h"
#include "AIO.h"
#include <stdint.h>

typedef struct {
    MyRio_Aio AOC[2];
    MyRio_Aio AIC[2];
} myRIOAio;

/* Initialize analog IO mapping and scaling. */
void myRIO_aio_init(myRIOAio *io);

/* Read force sensors (AI0/AI1). */
double myRIO_aio_read_fx(const myRIOAio *io);
double myRIO_aio_read_fy(const myRIOAio *io);

/* Write motor voltages (AO0/AO1). Values are clamped for safety. */
void myRIO_aio_write_volts(myRIOAio *io, double v_upper, double v_lower);

#ifdef __cplusplus
}
#endif

#endif /* myRIO_AIO_H */
