#include "drv8323.h"

#include "config.h"
#include "main.h"
#include "pwm.h"

#define DRV_FRAME_READ   (1U << 15) // 15 bit from 16 bit frame is 1 for read, 0 for write
#define DRV_ADDR_SHIFT   11U // 4 bits for address from bit 11 to bit 14 in the 16-bit frame
#define DRV_DATA_MASK    0x7FFU // 11 bits of data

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
    while ((SPI1->SR & SPI_SR_RXNE) != 0U) // flush stale data from previous transfer
    {
        (void)SPI1->DR;
    }

    DRV_CS_GPIO_Port->BSRR = (uint32_t)DRV_CS_Pin << 16; // set CS low
    delay_cycles(DRV_CS_EDGE_CYCLES); // t_SU_nSCS >= 50 ns: DRV timing, CS low before first SCLK edge

    *(volatile uint16_t *)&SPI1->DR = tx; // 16-bit access = one 16-bit frame in TX FIFO (DR is declared 32-bit, a 32-bit write would queue two frames)

    uint32_t t = DRV_SPI_TIMEOUT;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U && --t > 0U) // wait for RXNE flag to be set, indicating data is ready to read
    {
    }
    bool ok = (t > 0U);
    *rx = *(volatile uint16_t *)&SPI1->DR; 

    t = DRV_SPI_TIMEOUT;
    while ((SPI1->SR & SPI_SR_BSY) != 0U && --t > 0U) // wait for BSY flag to be cleared, indicating SPI is not busy
    {
    }

    delay_cycles(DRV_CS_EDGE_CYCLES); // t_H_nSCS >= 50 ns: DRV timing, CS low after last SCLK edge
    DRV_CS_GPIO_Port->BSRR = DRV_CS_Pin; // set CS high
    delay_cycles(DRV_CS_GAP_CYCLES); // t_HI_nSCS >= 400 ns: DRV timing, CS high between frames

    return ok && (t > 0U);
}

mod_status_t drv_init(void)
{
    uint32_t cr1 = SPI1->CR1; //read control register 1
    uint32_t ds = (SPI1->CR2 & SPI_CR2_DS) >> SPI_CR2_DS_Pos; // read data size from control register 2

    if ((cr1 & SPI_CR1_MSTR) == 0U || (cr1 & SPI_CR1_CPOL) != 0U ||
        (cr1 & SPI_CR1_CPHA) == 0U || ds != 15U)
    {
        return MOD_FAIL; // SPI not configured correctly: must be master, CPOL=0, CPHA=1, 16-bit data size
    }

    SPI1->CR1 |= SPI_CR1_SPE; // enable SPI1
    enabled = false; // driver is not enabled until drv_enable() is called
    return MOD_OK;
}

bool drv_enable(uint8_t *bad_addr)
{
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
    HAL_Delay(DRV_T_READY_MS);
    enabled = true;

    if (!drv_configure(bad_addr)) // sleep reset all registers to defaults (SLVSDJ3 8.5.1.1)
    {
        drv_disable();
        return false;
    }
    return true;
}

void drv_disable(void) // turn off PWM outputs first, then disable the DRV8323 driver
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
    if (!enabled || addr >= DRV_REG_COUNT) // check if driver is enabled and address is valid
    {
        return false;
    }
    uint16_t rx;
    if (!spi_xfer16((uint16_t)(DRV_FRAME_READ | ((uint32_t)addr << DRV_ADDR_SHIFT)), &rx)) // send read command and receive data
    {
        return false;
    }
    if (!enabled) // disabled by a fault during the frame: rx may be all ones from a sleeping DRV
    {
        return false;
    }
    *data = rx & DRV_DATA_MASK; // mask to get only the 11 bits of data
    return true;
}

bool drv_write(uint8_t addr, uint16_t data)
{
    if (!enabled || addr < DRV_REG_DRIVER || addr >= DRV_REG_COUNT || data > DRV_DATA_MASK) // check if driver is enabled, address is valid, and data is within 11 bits
    {
        return false;
    }
    uint16_t rx;
    return spi_xfer16((uint16_t)(((uint32_t)addr << DRV_ADDR_SHIFT) | data), &rx); // send write command with address and data
}

bool drv_configure(uint8_t *bad_addr) // configure the DRV8323 with predefined settings, return false and set bad_addr if any write fails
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
