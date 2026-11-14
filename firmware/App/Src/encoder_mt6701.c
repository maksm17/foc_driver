#include "encoder_mt6701.h"

#include "config.h"
#include "main.h"
#include "spi_bus.h"
#include "timing.h"

// MT6701 magnetic encoder over SPI1 (shared, see spi_bus): SSI, mode 2, read as 2 x 13 bit.
// Read only: the chip has no data input. ENC_CS also enables the buffer U6 that drives MISO.
// The chip drives D13 only on the 1st rising clock edge, so the 1st falling edge samples junk:
// 24 data bits need 25 clocks. We clock 26, drop the junk bit (top) and the extra bit (bottom).

#define HALF_BITS  13U
#define HALF_MASK  0x1FFFU
#define EXTRA_BITS 1U                                   // clocked after CRC0
#define FRAME_MASK ((1UL << MT6701_FRAME_BITS) - 1UL)  // also removes the junk bit

static enc_stats_t stats;

mod_status_t enc_init(void)
{
    stats = (enc_stats_t){ 0 };
    while (HAL_GetTick() < ENC_POWER_UP_MS) // chip and MCU power up together, it needs up to 1 ms
    {
    }

    uint16_t angle;
    uint32_t raw;
    return (enc_read(&angle, &raw) == MT6701_CRC_BAD) ? MOD_FAIL : MOD_OK; // no chip: MISO pulled up = all ones, bad CRC
}

mt6701_status_t enc_read(uint16_t *angle, uint32_t *raw_frame)
{
    uint16_t hi = 0U;
    uint16_t lo = 0U;

    uint32_t lock = spi_bus_lock();
    bool ok = spi_bus_use(SPI_BUS_ENC); // clock to idle high before CS goes low

    ENC_CS_GPIO_Port->BSRR = (uint32_t)ENC_CS_Pin << 16; // CS low: chip starts, buffer U6 drives MISO
    timing_delay_cycles(ENC_CS_SETUP_CYCLES);             // TL >= 100 ns
    ok = spi_bus_xfer(0U, &hi) && ok;                    // junk bit + bits 23..12 (what we send does not matter)
    ok = spi_bus_xfer(0U, &lo) && ok;                    // bits 11..0 + extra bit
    timing_delay_cycles(ENC_CS_HOLD_CYCLES);              // TH >= 0.5 clock period
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;                  // CS high

    spi_bus_unlock(lock);

    uint32_t both = ((uint32_t)(hi & HALF_MASK) << HALF_BITS) | (lo & HALF_MASK);
    uint32_t frame = (both >> EXTRA_BITS) & FRAME_MASK;
    *raw_frame = frame;

    stats.reads++;
    mt6701_status_t st = ok ? mt6701_parse(frame, angle) : MT6701_CRC_BAD; // SPI timeout counts as a bad frame
    if (st == MT6701_CRC_BAD)
    {
        stats.crc_bad++;
        stats.bad_in_row++;
    }
    else
    {
        stats.bad_in_row = 0U;
        if (st != MT6701_OK)
        {
            stats.field_bad++;
        }
    }
    return st;
}

enc_stats_t enc_stats(void)
{
    return stats;
}

/* Register legend
 * RM0440 Rev 9 (datasheets/): GPIOx->BSRR p. 357, write 1 = pin high (bits 0..15) or low (bits 16..31)
 * SPI1 registers: see spi_bus.c
 * MT6701 Rev 1.5 (datasheets/MT6701QT-STD.pdf):
 *   6.8    p. 22  SSI interface
 *   6.8.1  p. 23  SSI timing: TL, TH, max clock; Figure 24 shows data driven on the rising edge
 *   6.8.2  p. 24  frame format, status bits, CRC (Figure 25 hides the junk first bit, measured 2026-11-14)
 *   pins   p. 3   SOP-8 MODE pin 2 = ABZ or I2C/SSI, high = SSI (jumper JP2 to 3V3, Figure 22 p. 22)
 */
