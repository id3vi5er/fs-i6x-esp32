/* Funkteil des ESP32-C3 als Rohdaten-Empfänger.  SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* 16 MS/s, I in Bit 0-9, Q in Bit 10-19, Verstärkung in Bit 20-27 */
#ifdef ESP_PLATFORM
#define RADIO_IQ ((const uint32_t *)0x3fca0000)
#else
extern uint32_t radio_iq[]; /* PC-Simulation, test/sim_link.py */
#define RADIO_IQ ((const uint32_t *)radio_iq)
#endif
#define RADIO_MAX 31984u                         /* Samples je Mitschnitt, 2 ms */

typedef struct {
    int64_t start_us;
    unsigned pairs; /* 0: Mitschnitt unvollständig */
} radio_capture_t;

void radio_init(void);
/* Kanal n liegt bei 2400 + n / 2 MHz. Der Oszillator steht danach 4 MHz darunter. */
void radio_tune(unsigned channel);
/* Verstärkungsstufe, etwa 1 dB je Schritt. Sie bleibt fest: Die Regelung des WLAN-Teils springt bei einem
 * fremden Signal alle 20 us um und zerstört dabei jedes Mal ein bis zwei Bits. */
#define RADIO_GAIN_MAX 76
void radio_gain(unsigned index);
/* Bits (höchstes zuerst) mit 500 kbit/s und 186 kHz Hub ab start_us auf dem abgestimmten Kanal senden, um cfo_hz
 * verschoben. false: zu spät dran, nichts gesendet. Danach muss neu abgestimmt werden. Sperrt solange Interrupts. */
bool radio_transmit(const uint8_t *bits, unsigned count, int32_t cfo_hz, int64_t start_us);
/* Sperrt für die Dauer des Mitschnitts alle Interrupts. */
void radio_capture(unsigned pairs, radio_capture_t *c);
