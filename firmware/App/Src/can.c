#include "can.h"
#include "config.h"
#include "main.h"

// FDCAN1, classic CAN 1 Mbit/s (bit timing set in CubeMX). The RX interrupt copies frames into a
// ring buffer, the main loop takes them out. Sending goes straight into the 3-slot hardware TX FIFO.

_Static_assert((CAN_RX_BUF_SIZE & (CAN_RX_BUF_SIZE - 1U)) == 0U,
               "CAN_RX_BUF_SIZE must be a power of two");

#define RX_MASK (CAN_RX_BUF_SIZE - 1U)

#define FILTER_OWN_ID    0U
#define FILTER_BROADCAST 1U

#define LEC_NONE      0U
#define LEC_NO_CHANGE 7U

extern FDCAN_HandleTypeDef hfdcan1;

static volatile can_frame_t rx_buf[CAN_RX_BUF_SIZE];
static volatile uint32_t rx_head; // written only by ISR
static volatile uint32_t rx_tail; // written only by main loop
static volatile uint32_t rx_count;
static volatile uint32_t rx_drop;
static uint32_t tx_count;
static uint32_t tx_drop;
static uint32_t bus_off_count;
static uint32_t err_count[CAN_ERR_TYPES];
static uint32_t last_psr; // PSR is read only in can_poll: each read resets LEC to 7

static mod_status_t config_filter(uint32_t index, uint16_t id)
{
    FDCAN_FilterTypeDef f = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = index,
        .FilterType = FDCAN_FILTER_DUAL, // passes ID1 or ID2: both the same = exactly one ID
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = id,
        .FilterID2 = id,
    };
    return (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) == HAL_OK) ? MOD_OK : MOD_FAIL;
}

mod_status_t can_init(void)
{
    rx_head = 0U;
    rx_tail = 0U;
    rx_count = 0U;
    rx_drop = 0U;
    tx_count = 0U;
    tx_drop = 0U;
    bus_off_count = 0U;
    for (uint32_t i = 0U; i < CAN_ERR_TYPES; i++)
    {
        err_count[i] = 0U;
    }
    last_psr = 0U;

    if (config_filter(FILTER_OWN_ID, CAN_NODE_ID) != MOD_OK ||
        config_filter(FILTER_BROADCAST, CAN_BROADCAST_ID) != MOD_OK)
    {
        return MOD_FAIL;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return MOD_FAIL;
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
    {
        return MOD_FAIL;
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) // leaves INIT: from here the node is on the bus
    {
        return MOD_FAIL;
    }
    return MOD_OK;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void)RxFifo0ITs;
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[8];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        uint32_t next = (rx_head + 1U) & RX_MASK;
        if (next == rx_tail)
        {
            rx_drop++;
            continue; // frame already taken out of the hardware FIFO, so it is lost
        }
        volatile can_frame_t *slot = &rx_buf[rx_head];
        uint8_t len = (header.DataLength > 8U) ? 8U : (uint8_t)header.DataLength; // classic CAN: DLC 0..8 = bytes
        slot->id = (uint16_t)header.Identifier;
        slot->len = len;
        for (uint8_t i = 0U; i < len; i++)
        {
            slot->data[i] = data[i];
        }
        rx_head = next; // last: the main loop sees the slot only when it is complete
        rx_count++;
    }
}

bool can_receive(can_frame_t *out)
{
    if (rx_tail == rx_head)
    {
        return false;
    }
    volatile can_frame_t *slot = &rx_buf[rx_tail];
    out->id = slot->id;
    out->len = slot->len;
    for (uint8_t i = 0U; i < slot->len; i++)
    {
        out->data[i] = slot->data[i];
    }
    rx_tail = (rx_tail + 1U) & RX_MASK;
    return true;
}

bool can_send(const can_frame_t *frame)
{
    if (frame->len > 8U || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
    {
        tx_drop++;
        return false;
    }
    FDCAN_TxHeaderTypeDef header = {
        .Identifier = frame->id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = frame->len, // FDCAN_DLC_BYTES_0..8 are the values 0..8
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0U,
    };
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, frame->data) != HAL_OK)
    {
        tx_drop++;
        return false;
    }
    tx_count++;
    return true;
}

void can_poll(void)
{
    uint32_t psr = FDCAN1->PSR;
    last_psr = psr;
    uint32_t lec = psr & FDCAN_PSR_LEC; // LEC is bits 2:0
    if (lec != LEC_NONE && lec != LEC_NO_CHANGE)
    {
        err_count[lec]++; // several errors between two polls count as one
    }

    // Bus-off: the controller sets INIT itself and stops. Clearing INIT starts the recovery:
    // it waits for 129 x 11 recessive bits (~1.4 ms at 1 Mbit/s), then rejoins with counters at 0.
    if ((psr & FDCAN_PSR_BO) != 0U && (FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
        bus_off_count++;
    }
}

void can_get_stats(can_stats_t *out)
{
    uint32_t ecr = FDCAN1->ECR;
    uint32_t psr = last_psr;

    out->rx_count = rx_count;
    out->rx_drop = rx_drop;
    out->tx_count = tx_count;
    out->tx_drop = tx_drop;
    out->bus_off_count = bus_off_count;
    for (uint32_t i = 0U; i < CAN_ERR_TYPES; i++)
    {
        out->err_count[i] = err_count[i];
    }
    out->tec = (uint8_t)((ecr & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos);
    out->rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
    out->error_passive = (psr & FDCAN_PSR_EP) != 0U;
    out->bus_off = (psr & FDCAN_PSR_BO) != 0U;
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, chapter 44 FD controller area network (FDCAN), local copy: datasheets/rm0440-...pdf
 * p. = page printed in the footer (same as the PDF page number)
 *
 * FDCAN1->CCCR   44.4.6  p. 1987  main control; bit INIT = 1: controller stopped (config allowed, not on the bus).
 *                                 Set by HAL during init, cleared by HAL_FDCAN_Start, set by hardware at bus-off
 * FDCAN1->ECR    44.4.12 p. 1992  error counters: TEC (our sending errors), REC (receiving errors)
 * FDCAN1->PSR    44.4.13 p. 1993  bus state: EP = error passive (a counter > 127), BO = bus-off (TEC > 255),
 *                                 LEC = last error type (e.g. 3 = ACK error: nobody confirmed our frame),
 *                                 reset to 7 by every read of PSR (Ctrl+F "LEC[2:0]: Last error code")
 *
 * Also read:
 *   44.3.3 p. 1956   bit timing: Sync + Seg1 + Seg2, sample point (Ctrl+F "Bit timing")
 *   44.3.5 p. 1966   error management, Figure 669 error state diagram (Ctrl+F "Error management")
 *   p. 1994          bus-off recovery: 129 x 11 recessive bits after clearing INIT (Ctrl+F "recovery sequence")
 * --------------------------------------------------------------------------------------------- */
