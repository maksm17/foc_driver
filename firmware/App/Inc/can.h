#ifndef CAN_H
#define CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "status.h"

// Error types = LEC codes (RM0440 FDCAN_PSR): 0 none, 1 stuff, 2 form, 3 ACK, 4 bit1, 5 bit0, 6 CRC, 7 no change
#define CAN_ERR_TYPES 8U

typedef struct
{
    uint16_t id; // standard 11-bit ID
    uint8_t len; // 0..8
    uint8_t data[8];
} can_frame_t;

typedef struct
{
    uint32_t rx_count; // frames put into the buffer
    uint32_t rx_drop; // frames lost: buffer full
    uint32_t tx_count; // frames queued for sending
    uint32_t tx_drop; // frames refused: TX FIFO full (nobody ACKs?)
    uint32_t bus_off_count; // bus-off recoveries started
    uint32_t err_count[CAN_ERR_TYPES]; // errors seen by can_poll, by type (index = LEC code)
    uint8_t tec; // transmit error counter, > 127 = error passive
    uint8_t rec; // receive error counter
    bool error_passive;
    bool bus_off;
} can_stats_t;

mod_status_t can_init(void); // filters: own node ID + broadcast 0x000, start, RX interrupt
void can_poll(void); // call every loop: bus-off recovery, error counting
bool can_send(const can_frame_t *frame); // false = TX FIFO full, frame not sent
bool can_receive(can_frame_t *out); // false = buffer empty, *out untouched
void can_get_stats(can_stats_t *out);

#endif // CAN_H
