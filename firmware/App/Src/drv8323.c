#include "drv8323.h"

#include "config.h"
#include "main.h"
#include "pwm.h"
#include "spi_bus.h"
#include "timing.h"

// DRV8323 gate driver over SPI1 (shared, see spi_bus): 16-bit frames, mode 1, CS by hand.
// While DRV_EN = 0 it sleeps: SPI does not answer and all registers are lost.

#define DRV_FRAME_READ   (1U << 15) // bit 15: 1 = read, 0 = write
#define DRV_ADDR_SHIFT   11U // bits 14..11: register address
#define DRV_DATA_MASK    0x7FFU // bits 10..0: data

static bool enabled;

typedef struct
{
    uint8_t addr;
    uint16_t value;
} drv_reg_value_t;

static const drv_reg_value_t drv_config[] = {
    { DRV_REG_DRIVER,  DRV_CFG_DRIVER  },
    { DRV_REG_GATE_HS, DRV_CFG_GATE_HS },
    { DRV_REG_GATE_LS, DRV_CFG_GATE_LS },
    { DRV_REG_OCP,     DRV_CFG_OCP     },
    { DRV_REG_CSA,     DRV_CFG_CSA     },
};

#define DRV_CONFIG_COUNT (sizeof(drv_config) / sizeof(drv_config[0]))

static bool spi_xfer16(uint16_t tx, uint16_t *rx)
{
    uint32_t lock = spi_bus_lock(); // the whole CS-low part at once, the ADC interrupt waits ~4 us
    bool ok = spi_bus_use(SPI_BUS_DRV); // clock to idle low before CS goes low (SLVSDJ3 8.5.1.1)

    DRV_CS_GPIO_Port->BSRR = (uint32_t)DRV_CS_Pin << 16; // CS low (upper half of BSRR = pin low)
    timing_delay_cycles(DRV_CS_EDGE_CYCLES); // t_SU_nSCS >= 50 ns
    ok = spi_bus_xfer(tx, rx) && ok;
    timing_delay_cycles(DRV_CS_EDGE_CYCLES); // t_H_nSCS >= 50 ns
    DRV_CS_GPIO_Port->BSRR = DRV_CS_Pin; // CS high

    spi_bus_unlock(lock);
    timing_delay_cycles(DRV_CS_GAP_CYCLES); // t_HI_nSCS >= 400 ns between frames; outside the lock
    return ok;
}

mod_status_t drv_init(void) // SPI settings are checked by spi_bus_init, call it first
{
    enabled = false;
    return MOD_OK;
}

bool drv_enable(uint8_t *bad_addr)
{
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
    HAL_Delay(DRV_T_READY_MS);
    enabled = true;

    if (!drv_configure(bad_addr)) // sleep erased all registers (SLVSDJ3 8.5.1.1)
    {
        drv_disable();
        return false;
    }
    return true;
}

void drv_disable(void) // order matters: MOE = 0 first, then DRV_EN = 0 (SLVSDJ3 8.4.1.1)
{
    pwm_outputs_off();
    enabled = false;
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
}

bool drv_is_enabled(void)
{
    return enabled;
}

bool drv_read(uint8_t addr, uint16_t *data)
{
    if (!enabled || addr >= DRV_REG_COUNT)
    {
        return false;
    }
    uint16_t rx;
    if (!spi_xfer16((uint16_t)(DRV_FRAME_READ | ((uint32_t)addr << DRV_ADDR_SHIFT)), &rx))
    {
        return false;
    }
    if (!enabled) // disabled by a fault during the frame: rx may be all ones from a sleeping DRV
    {
        return false;
    }
    *data = rx & DRV_DATA_MASK;
    return true;
}

bool drv_write(uint8_t addr, uint16_t data)
{
    if (!enabled || addr < DRV_REG_DRIVER || addr >= DRV_REG_COUNT || data > DRV_DATA_MASK) // 0x00, 0x01 are read only
    {
        return false;
    }
    uint16_t rx;
    return spi_xfer16((uint16_t)(((uint32_t)addr << DRV_ADDR_SHIFT) | data), &rx);
}

bool drv_configure(uint8_t *bad_addr) // write every register and read it back; on error *bad_addr = that register
{
    for (uint32_t i = 0; i < DRV_CONFIG_COUNT; i++)
    {
        uint16_t readback;
        *bad_addr = drv_config[i].addr;

        if (!drv_write(drv_config[i].addr, drv_config[i].value) ||
            !drv_read(drv_config[i].addr, &readback) ||
            readback != drv_config[i].value)
        {
            return false;
        }
    }
    return true;
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 *
 * SPI1 registers: see spi_bus.c
 * DRV_CS_GPIO->BSRR   9.4.7   p. 357    write 1 to set (bits 0..15) or reset (bits 16..31) a pin
 *
 * DRV8323 datasheet SLVSDJ3D, ../foc_driver/docs/drv8323.pdf (page = footer):
 *   7.6       p. 19      SPI timing (t_SU_nSCS, t_H_nSCS, t_HI_nSCS)
 *   8.4.1.1   p. 51      sleep mode, order of MOE and ENABLE
 *   8.5.1.1   p. 53      SPI frame format; registers reset in sleep
 *   Table 8-10 p. 55     register map; Tables 8-12..8-19 p. 56..62 bit fields
 * --------------------------------------------------------------------------------------------- */
