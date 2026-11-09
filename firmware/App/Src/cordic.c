#include "cordic.h"

#include <math.h>

#include "config.h"
#include "main.h"

// CSR values, named by meaning (register legend at the end of this file)
#define CSR_FUNC_COSINE  (0UL << CORDIC_CSR_FUNC_Pos)                          // function cosine: result 1 = m*cos, result 2 = m*sin
#define CSR_PRECISION    ((uint32_t)CORDIC_PRECISION << CORDIC_CSR_PRECISION_Pos) // iterations / 4 = clock cycles per calculation
#define CSR_TWO_RESULTS  CORDIC_CSR_NRES                                       // read 2 results from RDATA (cos, then sin)
#define CSR_TWO_ARGS     CORDIC_CSR_NARGS                                      // write 2 arguments to WDATA (angle, then modulus)
#define CSR_32BIT_DATA   0UL                                                   // RESSIZE = ARGSIZE = 0: arguments and results are 32-bit q1.31

#define CORDIC_MODULUS_ONE 0x7FFFFFFFUL           // argument 2 (vector length m) = largest q1.31 value, 1 - 2^-31
#define CORDIC_ANGLE_SHIFT (32U - ENC_BITS)       // 14-bit counts -> top bits of a 32-bit word, full turn = 2^32
#define Q31_TO_FLOAT       (1.0f / 2147483648.0f) // q1.31 -> float: divide by 2^31 (as a multiply)

#define CORDIC_SELFTEST_TOL 0.001f // init self test: sin(0) and cos(0) - 1 must be smaller than this

mod_status_t cordic_init(void) // CORDIC on registers (no HAL); pattern: 1. clock on, 2. configure, 3. use
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN; // 1. clock on, without it register writes are ignored
    (void)RCC->AHB1ENR;                   //    dummy read: waits until the clock is really on before the first CORDIC access

    CORDIC->CSR = CSR_FUNC_COSINE | CSR_PRECISION | CSR_TWO_RESULTS | CSR_TWO_ARGS | CSR_32BIT_DATA; // 2. configure; interrupt/DMA off

    float s;
    float c;
    cordic_sincos(0U, &s, &c); // 3. self test: angle 0 must give sin = 0, cos = 1
    if ((fabsf(s) > CORDIC_SELFTEST_TOL) || (fabsf(c - 1.0f) > CORDIC_SELFTEST_TOL))
    {
        return MOD_FAIL;
    }
    return MOD_OK;
}

void cordic_sincos(uint16_t counts, float *sin_out, float *cos_out) // counts: electrical angle 0..2^ENC_BITS-1 = 0..2pi; not reentrant, CORDIC belongs to one context (later: FOC ISR)
{
    int32_t angle_q31 = (int32_t)((uint32_t)counts << CORDIC_ANGLE_SHIFT); // 0..pi -> 0..+1, pi..2pi wraps to -1..0 = -pi..0

    CORDIC->WDATA = (uint32_t)angle_q31; // argument 1: angle as a fraction of pi
    CORDIC->WDATA = CORDIC_MODULUS_ONE;  // argument 2: modulus; the last argument write starts the calculation

    int32_t cos_q31 = (int32_t)CORDIC->RDATA; // result 1; if not ready yet the bus waits (zero-overhead mode), no polling needed
    int32_t sin_q31 = (int32_t)CORDIC->RDATA; // result 2; reading the last result frees CORDIC for the next calculation

    *cos_out = (float)cos_q31 * Q31_TO_FLOAT;
    *sin_out = (float)sin_q31 * Q31_TO_FLOAT;
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 (STM32G4 reference manual), search the PDF (Ctrl+F) for the name in [brackets]
 * https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf
 *
 * RCC->AHB1ENR   [RCC_AHB1ENR]      clock on/off switches for AHB1 peripherals; bit CORDICEN = CORDIC clock
 *                                   why the dummy read: [Delay after an RCC peripheral clock enabling]
 * CORDIC->CSR    [CORDIC_CSR]       settings: FUNC (which function), PRECISION (iterations / 4),
 *                                   NRES/NARGS (1 or 2 results/arguments), RESSIZE/ARGSIZE (32 or 16 bit),
 *                                   IEN/DMAREN/DMAWEN (interrupt, DMA), RRDY (read only: result ready)
 * CORDIC->WDATA  [CORDIC_WDATA]     write arguments here, in order; the last one starts the calculation
 * CORDIC->RDATA  [CORDIC_RDATA]     read results here, in order; the bus waits until the result is ready
 *
 * Also read: function table (cosine: arguments angle, modulus; results cos, sin), precision table
 * (error vs PRECISION), "zero-overhead" mode. All in chapter [Cordic coprocessor (CORDIC)].
 * --------------------------------------------------------------------------------------------- */
