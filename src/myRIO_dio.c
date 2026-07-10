#include "myRIO_dio.h"
#include <string.h>
#include <stdio.h>

#include "DIO.h"

/* -------------------------------------------------------------------------
 * Mask Definition for 12-bit stability check.
 * 0x0FFF corresponds to binary 0000 1111 1111 1111.
 * This ensures we only compare the first 12 bits (Indices 0-11),
 * ignoring the last 4 bits (Indices 12-15) which are prone to noise.
 * ------------------------------------------------------------------------- */
#define STABILITY_MASK 0x0FFF

void myRIO_dio_init_mapping(myRIODio *io) {
    int i;

    for (i = 0; i < 8; i++) {
        io->A[i].dir     = DIOA_70DIR;    io->A[i].out     = DIOA_70OUT;    io->A[i].in     = DIOA_70IN;    io->A[i].bit     = i;
        io->A[i + 8].dir = DIOA_158DIR;   io->A[i + 8].out = DIOA_158OUT;   io->A[i + 8].in  = DIOA_158IN;   io->A[i + 8].bit  = i;

        io->B[i].dir     = DIOB_70DIR;    io->B[i].out     = DIOB_70OUT;    io->B[i].in     = DIOB_70IN;    io->B[i].bit     = i;
        io->B[i + 8].dir = DIOB_158DIR;   io->B[i + 8].out = DIOB_158OUT;   io->B[i + 8].in  = DIOB_158IN;   io->B[i + 8].bit  = i;
    }

    /* C Port mapping for control signals */
    for (i = 5; i < 8; i++) {
        io->C[i].dir = DIOC_70DIR;
        io->C[i].out = DIOC_70OUT;
        io->C[i].in  = DIOC_70IN;
        io->C[i].bit = i;
    }
}

/*
 * Helper: Convert raw 16-bit port value to angle (degrees).
 * Based on original logic:
 * Bit 0 (DIO0) -> 180 deg
 * Bit 1 (DIO1) -> 90 deg
 * ...
 * Bit 15 ->
 */
static double raw_port_to_angle_deg(uint16_t raw) {
    double w = 180.0;
    double ang = 0.0;
    int i;

    /* Iterate from Bit 0 to Bit 15 */
    for (i = 0; i < 16; i++) {
        /* Check if the i-th bit is set */
        if ((raw >> i) & 0x01) {
            ang += w;
        }
        w *= 0.5;
    }
    return ang;
}

/*
 * Function: myRIO_dio_read_encoders_stable
 * Purpose: Reads encoder values twice to check for stability.
 * logic:
 * 1. Reads Port A and B (a1, b1).
 * 2. Reads Port A and B again (a2, b2).
 * 3. Compares only the first 12 bits using STABILITY_MASK.
 * 4. If stable, returns 1 and outputs the angle from the 2nd read (a2, b2).
 * 5. If unstable, returns 0.
 */
int myRIO_dio_read_encoders_stable(myRIODio *io, double *upper_deg, double *lower_deg) {
    uint16_t a1, b1;
    uint16_t a2, b2;

    /* 1. First Read */
    a1 = Read_DIOA_AllBit();
    b1 = Read_DIOB_AllBit();

    /* 2. Second Read (Stability Check) */
    a2 = Read_DIOA_AllBit();
    b2 = Read_DIOB_AllBit();

    /* 3. Compare with Mask (Only check the first 12 bits) */
    /* Note: (a1 & MASK) filters out the noisy lower 4 bits. */
    if ((a1 & STABILITY_MASK) != (a2 & STABILITY_MASK)) {
        /* Unstable read on Port A.
         * High bits changed between reads.
         * Update output variables with the latest value (a2) anyway,
         * but return 0 to signal the system that data is unreliable. */
        *upper_deg = raw_port_to_angle_deg(a2);
        *lower_deg = raw_port_to_angle_deg(b2);
        return 0; /* Return Unstable status */
    }

    if ((b1 & STABILITY_MASK) != (b2 & STABILITY_MASK)) {
        /* Unstable read on Port B. */
        *upper_deg = raw_port_to_angle_deg(a2);
        *lower_deg = raw_port_to_angle_deg(b2);
        return 0; /* Return Unstable status */
    }

    /* 4. Stable Calculation
     * The high 12 bits are stable. We use the NEW value (a2/b2) for conversion.
     * This preserves the full 16-bit precision (including the low 4 bits)
     * from the most recent timestamp. */
    *upper_deg = raw_port_to_angle_deg(a2);
    *lower_deg = raw_port_to_angle_deg(b2);

    return 1; /* Return Stable status */
}

NiFpga_Bool myRIO_dio_read_loop_enable(myRIODio *io) {
    /* Loop enable is a single bit on Port C, keep using standard Dio_ReadBit */
    io->dioC[5] = Dio_ReadBit(&io->C[5]);
    return io->dioC[5];
}

void myRIO_dio_write_reward_start(myRIODio *io, int reward_on) {
    /* Outputs are infrequent, standard Dio_WriteBit is fine */
    Dio_WriteBit(&io->C[6], reward_on ? 0b1 : 0b0);
}
