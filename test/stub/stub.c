/* Ersetzt Uhr und Funkteil des ESP32-C3 durch Rückrufe nach Python (test/sim_link.py). */
#include "esp_timer.h"
#include "radio.h"
uint32_t radio_iq[32768];
static int64_t now_us;
unsigned stub_gain;
void radio_gain(unsigned index) { stub_gain = index; now_us += 4; }
static void (*tune_cb)(unsigned);
static void (*capture_cb)(int64_t start_us, unsigned pairs);
static unsigned tune_us, work_us;
void (*send_cb)(int64_t start_us, int32_t cfo_hz, const uint8_t *bits, unsigned count);
bool radio_transmit(const uint8_t *bits, unsigned count, int32_t cfo_hz, int64_t start_us) {
    now_us += 60;
    if (now_us >= start_us) return false;
    if (send_cb) send_cb(start_us, cfo_hz, bits, count);
    now_us = start_us + 2 * count + 60;
    return true;
}
void stub_setup(void (*t)(unsigned), void (*c)(int64_t, unsigned), unsigned tune, unsigned work) {
    tune_cb = t; capture_cb = c; tune_us = tune; work_us = work; now_us = 1000000;
}
int64_t esp_timer_get_time(void) { return now_us++; } /* jede Abfrage kostet 1 us */
void radio_tune(unsigned channel) { now_us += tune_us; tune_cb(channel); }
void radio_capture(unsigned pairs, radio_capture_t *c) {
    if (pairs > RADIO_MAX) pairs = RADIO_MAX;
    now_us += 40;
    c->start_us = now_us;
    c->pairs = pairs;
    capture_cb(now_us, pairs);
    now_us += pairs / 16 + (int64_t)work_us * pairs / 20000; /* Rechenzeit gleich mit verbuchen */
}
