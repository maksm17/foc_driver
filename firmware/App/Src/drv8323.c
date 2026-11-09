#include "drv8323.h"

#include "config.h"
#include "main.h"
#include "pwm.h"

// DRV8323 gate driver over SPI1: 16-bit frames, mode 1, CS by hand.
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

static void delay_cycles(uint32_t n) // busy wait for at least n CPU cycles
{
    while (n-- > 0U)
    {
        __NOP();
    }
}

static bool spi_xfer16(uint16_t tx, uint16_t *rx)
{
    while ((SPI1->SR & SPI_SR_RXNE) != 0U) // throw away old data
    {
        (void)SPI1->DR;
    }

    DRV_CS_GPIO_Port->BSRR = (uint32_t)DRV_CS_Pin << 16; // CS low (upper half of BSRR = pin low)
    delay_cycles(DRV_CS_EDGE_CYCLES); // t_SU_nSCS >= 50 ns

    *(volatile uint16_t *)&SPI1->DR = tx; // 16-bit write = one frame (a 32-bit write would send two)

    uint32_t t = DRV_SPI_TIMEOUT;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U && --t > 0U) // wait for the answer
    {
    }
    bool ok = (t > 0U);
    *rx = *(volatile uint16_t *)&SPI1->DR;

    t = DRV_SPI_TIMEOUT;
    while ((SPI1->SR & SPI_SR_BSY) != 0U && --t > 0U) // wait until the last bit is out
    {
    }

    delay_cycles(DRV_CS_EDGE_CYCLES); // t_H_nSCS >= 50 ns
    DRV_CS_GPIO_Port->BSRR = DRV_CS_Pin; // CS high
    delay_cycles(DRV_CS_GAP_CYCLES); // t_HI_nSCS >= 400 ns between frames

    return ok && (t > 0U);
}

mod_status_t drv_init(void)
{
    uint32_t cr1 = SPI1->CR1;
    uint32_t ds = (SPI1->CR2 & SPI_CR2_DS) >> SPI_CR2_DS_Pos; // data size - 1

    if ((cr1 & SPI_CR1_MSTR) == 0U || (cr1 & SPI_CR1_CPOL) != 0U ||
        (cr1 & SPI_CR1_CPHA) == 0U || ds != 15U)
    {
        return MOD_FAIL; // CubeMX must set: master, mode 1 (CPOL 0, CPHA 1), 16 bit
    }

    SPI1->CR1 |= SPI_CR1_SPE;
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
 * SPI1->CR1           42.9.1  p. 1874   MSTR = master; CPOL/CPHA = SPI mode; SPE = SPI on
 * SPI1->CR2           42.9.2  p. 1876   DS = frame size - 1 (15 = 16 bit)
 * SPI1->SR            42.9.3  p. 1878   RXNE = received data waiting; BSY = still sending
 * SPI1->DR            42.9.4  p. 1880   write = send, read = received data
 * DRV_CS_GPIO->BSRR   9.4.7   p. 357    write 1 to set (bits 0..15) or reset (bits 16..31) a pin
 *
 * DRV8323 datasheet SLVSDJ3D, ../foc_driver/docs/drv8323.pdf (page = footer):
 *   7.6       p. 19      SPI timing (t_SU_nSCS, t_H_nSCS, t_HI_nSCS)
 *   8.4.1.1   p. 51      sleep mode, order of MOE and ENABLE
 *   8.5.1.1   p. 53      SPI frame format; registers reset in sleep
 *   Table 8-10 p. 55     register map; Tables 8-12..8-19 p. 56..62 bit fields
 * --------------------------------------------------------------------------------------------- */
