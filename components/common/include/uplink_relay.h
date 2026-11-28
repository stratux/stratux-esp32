#pragma once
#include <stdbool.h>
#include <stdint.h>

// Hand-off of received UAT uplink (FIS-B) frames from the radio-side decoder
// (`uat`) to the GDL90 emitter (`gdl90_out`), which relays each one to the EFB
// as a GDL90 Uplink Data message (0x07). Lives in `common` because neither
// component may depend on the other.

#define UPLINK_RELAY_BYTES 432   // 8-byte header + 424 bytes application data

// Create the queue. Call once before any push/pop (gdl90_out_init does).
void uplink_relay_init(void);

// Producer side. Non-blocking; if the queue is full the frame is dropped
// (returns false) — the ground station repeats weather continuously.
bool uplink_relay_push(const uint8_t frame[UPLINK_RELAY_BYTES]);

// Consumer side. Non-blocking; returns true and fills `frame` if one was waiting.
bool uplink_relay_pop(uint8_t frame[UPLINK_RELAY_BYTES]);

// Lifetime counters: frames queued, dropped (queue full / not initialised), and
// taken by the emitter for sending.
void uplink_relay_stats(uint32_t *pushed, uint32_t *dropped, uint32_t *popped);
