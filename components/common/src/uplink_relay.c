#include "uplink_relay.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define RELAY_DEPTH 6

static StaticQueue_t s_qbuf;
static uint8_t s_qstore[RELAY_DEPTH * UPLINK_RELAY_BYTES];
static QueueHandle_t s_q;
static volatile uint32_t s_pushed, s_dropped, s_popped;

void uplink_relay_init(void)
{
    if (!s_q)
        s_q = xQueueCreateStatic(RELAY_DEPTH, UPLINK_RELAY_BYTES, s_qstore, &s_qbuf);
}

bool uplink_relay_push(const uint8_t frame[UPLINK_RELAY_BYTES])
{
    bool ok = s_q && xQueueSend(s_q, frame, 0) == pdTRUE;
    if (ok) s_pushed++; else s_dropped++;
    return ok;
}

bool uplink_relay_pop(uint8_t frame[UPLINK_RELAY_BYTES])
{
    bool ok = s_q && xQueueReceive(s_q, frame, 0) == pdTRUE;
    if (ok) s_popped++;
    return ok;
}

void uplink_relay_stats(uint32_t *pushed, uint32_t *dropped, uint32_t *popped)
{
    *pushed = s_pushed; *dropped = s_dropped; *popped = s_popped;
}
