#include "cordic.h"

#include <math.h>

#include "config.h"
#include "main.h"

// CORDIC: hardware sin/cos in ~6 cycles. Write 2 numbers in (angle, length), read 2 out (cos, sin).
// Numbers are int32 where 2^31 = 1.0 ("q1.31"). Registers: legend at the end of the file.

#define CSR_FUNC_COSINE  (0UL << CORDIC_CSR_FUNC_Pos)                          // gives cos, then sin
#define CSR_PRECISION    ((uint32_t)CORDIC_PRECISION << CORDIC_CSR_PRECISION_Pos) // clock cycles to work
#define CSR_TWO_RESULTS  CORDIC_CSR_NRES
#define CSR_TWO_ARGS     CORDIC_CSR_NARGS
#define CSR_32BIT_DATA   0UL

#define CORDIC_MODULUS_ONE 0x7FFFFFFFUL           // arrow length = 1.0
#define CORDIC_ANGLE_SHIFT (32U - ENC_BITS)       // one turn of counts = whole int32 range
#define Q31_TO_FLOAT       (1.0f / 2147483648.0f)

#define CORDIC_SELFTEST_TOL 0.001f

mod_status_t cordic_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
    (void)RCC->AHB1ENR; // wait until the clock really runs (2 cycles)

    CORDIC->CSR = CSR_FUNC_COSINE | CSR_PRECISION | CSR_TWO_RESULTS | CSR_TWO_ARGS | CSR_32BIT_DATA;

    float s;
    float c;
    cordic_sincos(0U, &s, &c); // self test: sin(0) = 0, cos(0) = 1
    if ((fabsf(s) > CORDIC_SELFTEST_TOL) || (fabsf(c - 1.0f) > CORDIC_SELFTEST_TOL))
    {
        return MOD_FAIL;
    }
    return MOD_OK;
}

// Call from one place only (later: FOC interrupt), an interrupt between the writes and reads mixes up results.
void cordic_sincos(uint16_t counts, float *sin_out, float *cos_out)
{
    int32_t angle_q31 = (int32_t)((uint32_t)counts << CORDIC_ANGLE_SHIFT); // 2nd half turn becomes negative: 270 deg = -90 deg

    CORDIC->WDATA = (uint32_t)angle_q31;
    CORDIC->WDATA = CORDIC_MODULUS_ONE; // second write starts the calculation

    int32_t cos_q31 = (int32_t)CORDIC->RDATA; // CPU waits here until the result is ready
    int32_t sin_q31 = (int32_t)CORDIC->RDATA;

    *cos_out = (float)cos_q31 * Q31_TO_FLOAT;
    *sin_out = (float)sin_q31 * Q31_TO_FLOAT;
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9 (STM32G4 reference manual), local copy: datasheets/rm0440-...pdf
 * https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf
 * p. = page printed in the footer (same as the PDF page number)
 *
 * RCC->AHB1ENR   7.4.14 p. 305    clock on/off switches for AHB1 peripherals; bit CORDICEN = CORDIC clock
 *                7.2.17 p. 285    why the dummy read: clock becomes active 2 cycles after the enable bit is set
 * CORDIC->CSR    17.4.1 p. 475    settings: FUNC (which function), PRECISION (cycles, 4 iterations each),
 *                                 NRES/NARGS (1 or 2 results/arguments), RESSIZE/ARGSIZE (32 or 16 bit),
 *                                 IEN/DMAREN/DMAWEN (interrupt, DMA), RRDY (read only: result ready)
 * CORDIC->WDATA  17.4.2 p. 477    write arguments here, in order; the last one starts the calculation
 * CORDIC->RDATA  17.4.3 p. 478    read results here, in order; the bus waits until the result is ready
 *
 * Also read in chapter 17 CORDIC coprocessor (p. 461..478):
 *   Table 105 p. 462    functions: cosine takes (angle, modulus), gives (m*cos, m*sin)
 *   17.3.3   p. 468     fixed point q1.31 / q1.15, angle as a fraction of pi
 *   17.3.5   p. 469     precision; Table 118 p. 471..472: error vs PRECISION (cycles)
 *   17.3.6   p. 472     zero-overhead mode (what cordic_sincos does)
 * --------------------------------------------------------------------------------------------- */
