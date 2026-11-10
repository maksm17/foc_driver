#include "spi_bus.h"

#include "config.h"
#include "main.h"

// SPI1 is shared by DRV8323 and MT6701, which need different modes and frame sizes.
// Only this file changes the SPI settings. Rule: every CS high before spi_bus_use().

#define DS_BITS(n)  (((uint32_t)(n) - 1U) << SPI_CR2_DS_Pos) // DS field = frame size - 1
#define MODE_MASK   (SPI_CR1_CPOL | SPI_CR1_CPHA)
#define DRV_MODE    SPI_CR1_CPHA   // mode 1: clock idle low, sample on the 2nd edge
#define ENC_MODE    SPI_CR1_CPOL   // mode 2: clock idle high, sample on the 1st (falling) edge
#define DRV_DS      DS_BITS(16U)
#define ENC_DS      DS_BITS(12U)

static spi_bus_dev_t current = SPI_BUS_NONE;

static bool wait_idle(void) // RM0440 "Standard disable procedure" p. 1841, steps 1-2
{
    uint32_t t = SPI_BUS_TIMEOUT;
    while ((SPI1->SR & (SPI_SR_FTLVL | SPI_SR_BSY)) != 0U && --t > 0U)
    {
    }
    return t > 0U;
}

static void drain_rx(void) // throw away anything still in the receive FIFO
{
    while ((SPI1->SR & SPI_SR_FRLVL) != 0U)
    {
        (void)*(volatile uint16_t *)&SPI1->DR;
    }
}

mod_status_t spi_bus_init(void)
{
    if ((SPI1->CR1 & SPI_CR1_MSTR) == 0U || (SPI1->CR1 & SPI_CR1_SSM) == 0U) // CubeMX: master, software CS
    {
        return MOD_FAIL;
    }
    current = SPI_BUS_NONE;
    return spi_bus_use(SPI_BUS_DRV) ? MOD_OK : MOD_FAIL;
}

bool spi_bus_use(spi_bus_dev_t dev)
{
    if (dev == current)
    {
        return true;
    }

    bool ok = wait_idle();
    SPI1->CR1 &= ~SPI_CR1_SPE; // mode and size may only change while SPI is off
    drain_rx();

    uint32_t cr1 = SPI1->CR1 & ~MODE_MASK;
    uint32_t cr2 = SPI1->CR2 & ~(SPI_CR2_DS | SPI_CR2_FRXTH); // FRXTH = 0: frames > 8 bit
    if (dev == SPI_BUS_ENC)
    {
        cr1 |= ENC_MODE;
        cr2 |= ENC_DS;
    }
    else
    {
        cr1 |= DRV_MODE;
        cr2 |= DRV_DS;
    }
    SPI1->CR2 = cr2;
    SPI1->CR1 = cr1 | SPI_CR1_SPE; // clock line moves to the new idle level now, while every CS is still high

    current = dev;
    return ok;
}

bool spi_bus_xfer(uint16_t tx, uint16_t *rx)
{
    drain_rx();

    *(volatile uint16_t *)&SPI1->DR = tx; // 16-bit write = one frame (a 32-bit write would send two)

    uint32_t t = SPI_BUS_TIMEOUT;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U && --t > 0U)
    {
    }
    bool ok = t > 0U;
    *rx = *(volatile uint16_t *)&SPI1->DR;

    return wait_idle() && ok; // last bit fully out before the caller raises CS
}

uint32_t spi_bus_lock(void) // blocks only the ADC interrupt; nFAULT (EXTI) still works
{
    uint32_t was_enabled = NVIC_GetEnableIRQ(ADC1_2_IRQn);
    NVIC_DisableIRQ(ADC1_2_IRQn);
    return was_enabled; // works when nested or when called from the ADC interrupt itself
}

void spi_bus_unlock(uint32_t was_enabled)
{
    if (was_enabled != 0U)
    {
        NVIC_EnableIRQ(ADC1_2_IRQn); // an ADC end that came meanwhile is pending: the ISR runs now, only late
    }
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 *
 * SPI1->CR1   42.9.1  p. 1874   CPOL/CPHA = mode; SPE = SPI on; MSTR = master; SSM = CS by software
 * SPI1->CR2   42.9.2  p. 1876   DS = frame size - 1; FRXTH = when RXNE fires (0 for frames > 8 bit)
 * SPI1->SR    42.9.3  p. 1878   RXNE = data waiting; BSY = busy; FTLVL/FRLVL = TX/RX FIFO level
 * SPI1->DR    42.9.4  p. 1880   write = send, read = received
 *
 * NVIC (ARM core, not in RM0440): NVIC_DisableIRQ/EnableIRQ switch one interrupt off/on.
 *
 * Also read: clock phase and polarity p. 1836..1837 (change CPOL/CPHA only with SPE = 0),
 *            standard disable procedure p. 1841.
 * --------------------------------------------------------------------------------------------- */
