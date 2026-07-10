#include "myRIO_aio.h"
#include <math.h>

#ifndef AO_SAFETY_LIMIT_V
#define AO_SAFETY_LIMIT_V 10.0
#endif

static inline double clamp_double(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void myRIO_aio_init(myRIOAio *io) {
    /* Prepare AO0/AO1 (volt outputs) and AI0/AI1 (sensor inputs). */
    io->AOC[0].val = AOC_0VAL; io->AOC[0].wght = (int)(AOC_0WGHT); io->AOC[0].ofst = 0; io->AOC[0].set = AOSYSGO; io->AOC[0].is_signed = NiFpga_True;
    io->AOC[1].val = AOC_1VAL; io->AOC[1].wght = (int)(AOC_1WGHT); io->AOC[1].ofst = 0; io->AOC[1].set = AOSYSGO; io->AOC[1].is_signed = NiFpga_True;

    io->AIC[0].val = AIC_0VAL; io->AIC[0].wght = (int)(AIC_0WGHT); io->AIC[0].ofst = 0; io->AIC[0].is_signed = NiFpga_True;
    io->AIC[1].val = AIC_1VAL; io->AIC[1].wght = (int)(AIC_1WGHT); io->AIC[1].ofst = 0; io->AIC[1].is_signed = NiFpga_True;

    /* Apply hardware scaling to convert raw register units <-> engineering units. */
    Aio_Scaling(&io->AOC[0]); Aio_Scaling(&io->AOC[1]);
    Aio_Scaling(&io->AIC[0]); Aio_Scaling(&io->AIC[1]);
}

double myRIO_aio_read_fx(const myRIOAio *io) {
    return Aio_Read((MyRio_Aio *)&io->AIC[0]);
}

double myRIO_aio_read_fy(const myRIOAio *io) {
    return Aio_Read((MyRio_Aio *)&io->AIC[1]);
}

void myRIO_aio_write_volts(myRIOAio *io, double v_upper, double v_lower) {
    double v0 = clamp_double(v_upper, -AO_SAFETY_LIMIT_V, AO_SAFETY_LIMIT_V);
    double v1 = clamp_double(v_lower, -AO_SAFETY_LIMIT_V, AO_SAFETY_LIMIT_V);
    Aio_Write(&io->AOC[0], v0);
    Aio_Write(&io->AOC[1], v1);
}
