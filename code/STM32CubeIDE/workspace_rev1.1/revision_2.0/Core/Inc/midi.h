/**
  ******************************************************************************
  * @file    midi.h
  * @brief   Zone -> note mapping and Note On/Off scheduling.
  *
  * The transport is injected as a callback: this module owns the musical
  * behaviour (note number, channel, velocity, 40 ms Note Off, eight voices)
  * and knows nothing about USB.  The USB-MIDI class supplies the callback.
  *
  * The zone itself is computed in hit.c from the values actually reported in
  * the DH frame, so the note, the host band and the telemetry cannot disagree
  * at a band boundary.  This module only consumes result.zone.
  ******************************************************************************
  */
#ifndef MIDI_H
#define MIDI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  Send one USB-MIDI 1.0 event packet (4 bytes).
  * @retval false when the transport is not ready or its queue is full.
  */
typedef bool (*midi_send_fn)(const uint8_t *packet, uint16_t length);

/** @brief Reset the voice table and attach the transport. */
void midi_init(midi_send_fn send);

/**
  * @brief Emit Note On for a finished hit and arm its Note Off.
  * @param zone        result.zone from hit.c; HIT_ZONE_NONE is ignored
  * @param peak        velocity reference, 0..2047
  * @param note_out    optional: MIDI note number actually sent
  * @param velocity_out optional: MIDI velocity actually sent
  * @param channel_out optional: MIDI channel 1..16
  * @retval true when the Note On packet was queued on the transport.
  */
bool midi_hit(uint8_t zone, uint16_t peak, uint8_t *note_out,
              uint8_t *velocity_out, uint8_t *channel_out);

/** @brief Send due Note Offs.  Main loop only; never blocks. */
void midi_poll(void);

/** @brief Notes whose Note Off has not been sent yet (diagnostics). */
uint8_t midi_active(void);

#ifdef __cplusplus
}
#endif

#endif /* MIDI_H */
