/* FS-i6X (OpenI6X, AFHDS 2A) mit einem nackten ESP32-C3 empfangen.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Befehle über USB (Zeile mit \n):
 *   LERNEN       Sender suchen und merken (auch: BOOT-Taste 1 s halten)
 *   VERGISS      gemerkten Sender löschen
 *   INFO         Sender, Sprungtabelle, Messwerte
 *   WERT <id> <zahl>  Messwert an die Fernbedienung senden, z.B. WERT 0 1234 für A1 = 12,34 V
 *   ANTWORT AN|AUS    Rückkanal; aus, wenn auch ein echter Empfänger antwortet
 *   RUECKFRAGE <us>   zum Einmessen: Antworten in diesem Abstand, nur als Rückfrage
 *   ROH <kanal> [<Verstärkung>]  Rohdaten zur Fehlersuche, Format siehe tools/anzeige.py
 *   TAKT <Verstärkung> [<kanal>]  einen oder alle Sprungkanäle je 1,5 s abhören:
 *                T <kanal> <us*256> <Lage> <Verstärkung> <Ablage> <Güte> <Typ, -1: CRC falsch>
 * Laufende Ausgabe, 50-mal je Sekunde: K <us> <gültig> <Qualität %> <14 Kanalwerte in us> */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "hal/usb_serial_jtag_ll.h"
#include "nvs_flash.h"

#include "link.h"
#include "radio.h"

#define LED        8 /* blaue LED des SuperMini, leuchtet bei 0 */
#define BUTTON     9 /* BOOT */
#define REPORT_US  20000

static char queue[4096], line[64], command[64];
static unsigned head, tail, used;
static int64_t reported, pressed;
static link_key_t key;
static bool known;

static void pump(void) {
    if (head == tail || !usb_serial_jtag_ll_txfifo_writable()) return;
    const unsigned at = tail % sizeof(queue);
    unsigned n = head - tail;
    if (n > sizeof(queue) - at) n = sizeof(queue) - at;
    if (n > 63) n = 63; /* ein volles USB-Paket bräuchte ein leeres hinterher */
    tail += (unsigned)usb_serial_jtag_ll_write_txfifo((const uint8_t *)queue + at, n);
    usb_serial_jtag_ll_txfifo_flush();
}
static void say(const char *text) {
    const unsigned n = strlen(text);
    if (sizeof(queue) - (head - tail) < n) return; /* niemand liest mit */
    for (unsigned i = 0; i < n; i++) queue[head++ % sizeof(queue)] = text[i];
}
static void drain(void) {
    const int64_t end = esp_timer_get_time() + 300000;
    while (head != tail && esp_timer_get_time() < end) pump();
}
static bool send_all(const uint8_t *data, size_t n) {
    int64_t end = esp_timer_get_time() + 1000000;
    while (n && esp_timer_get_time() < end) {
        if (!usb_serial_jtag_ll_txfifo_writable()) continue;
        const int sent = usb_serial_jtag_ll_write_txfifo(data, n > 63 ? 63 : n);
        usb_serial_jtag_ll_txfifo_flush();
        if (sent > 0) end = esp_timer_get_time() + 1000000;
        data += sent;
        n -= (size_t)sent;
    }
    return !n;
}

static void info(void);
/* Befehle, die den Empfang nicht unterbrechen */
static bool reply_command(const char *text) {
    unsigned id, value;
    int us;
    if (sscanf(text, "WERT %u %u", &id, &value) == 2) return id < 256 && value < 65536 && link_sensor((uint8_t)id, 0, (uint16_t)value);
    if (!strcmp(text, "ANTWORT AUS")) link_reply = false;
    else if (!strcmp(text, "ANTWORT AN")) link_reply = true, link_ask_always = false;
    else if (sscanf(text, "RUECKFRAGE %d", &us) == 1 && us >= 1200 && us <= 2600) link_reply_us = us, link_ask_always = link_reply = true;
    else return false;
    link_state.replies = link_state.late = link_state.asked = link_state.confirmed = 0;
    return true;
}
/* Läuft zwischen den Mitschnitten. false, wenn ein Befehl wartet. */
static bool step(void) {
    const int64_t now = esp_timer_get_time();
    pump();
    uint8_t c;
    while (usb_serial_jtag_ll_rxfifo_data_available() && usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1) {
        if (c == '\r') continue;
        if (c != '\n') {
            if (used < sizeof(line) - 1) line[used++] = (char)c;
            continue;
        }
        line[used] = 0;
        used = 0;
        if (!strcmp(line, "INFO"))
            info(); /* unterbricht den Empfang nicht */
        else if (reply_command(line))
            say("OK\n");
        else if (line[0])
            strcpy(command, line);
    }
    if (gpio_get_level(BUTTON))
        pressed = 0;
    else if (!pressed)
        pressed = now;
    else if (pressed > 0 && now - pressed > 1000000) {
        pressed = -1; /* bis zum Loslassen nur einmal */
        strcpy(command, "LERNEN");
    }
    gpio_set_level(LED, !link_alive());
    if (known && now - reported >= REPORT_US) {
        reported = now;
        char text[160];
        int n = snprintf(text, sizeof(text), "K %" PRId64 " %d %u", now, link_alive(), link_state.quality);
        for (unsigned i = 0; i < AF_CHANNELS; i++) n += snprintf(text + n, sizeof(text) - n, " %u", link_state.channel[i]);
        snprintf(text + n, sizeof(text) - n, "\n");
        say(text);
    }
    return !command[0];
}

static void load(void) {
    nvs_handle_t nvs;
    size_t size = sizeof(key);
    known = false;
    if (nvs_open("fs-i6x", NVS_READONLY, &nvs) != ESP_OK) return;
    known = nvs_get_blob(nvs, "sender", &key, &size) == ESP_OK && size == sizeof(key);
    nvs_close(nvs);
}
static bool store(bool keep) {
    nvs_handle_t nvs;
    if (nvs_open("fs-i6x", NVS_READWRITE, &nvs) != ESP_OK) return false;
    esp_err_t e = keep ? nvs_set_blob(nvs, "sender", &key, sizeof(key)) : nvs_erase_key(nvs, "sender");
    if (e == ESP_OK) e = nvs_commit(nvs);
    nvs_close(nvs);
    return e == ESP_OK;
}

static void info(void) {
    char text[200];
    snprintf(text, sizeof(text), "INFO Suche: %u Fenster zu %u us, %u Kennungen; Abstimmen max %u us, Dekodieren max %u us\n",
             link_state.scans, link_state.scan_us, link_state.syncs, link_state.tune_us, link_state.decode_us);
    say(text);
    if (!known) {
        say("INFO kein Sender gemerkt\n");
        return;
    }
    int n = snprintf(text, sizeof(text), "INFO Sender %02x%02x%02x%02x Kanaele", key.id[0], key.id[1], key.id[2], key.id[3]);
    for (unsigned i = 0; i < AF_HOPS; i++) n += snprintf(text + n, sizeof(text) - n, " %u", key.hop[i]);
    snprintf(text + n, sizeof(text) - n, "\n");
    say(text);
    const link_state_t *s = &link_state;
    snprintf(text, sizeof(text), "INFO Antworten %u, zu spaet %u, Rueckfragen %u, davon beantwortet %u\n", s->replies, s->late, s->asked, s->confirmed);
    say(text);
    snprintf(text, sizeof(text), "INFO Pakete %u von %u abgehoert, %u uebersprungen, %u-mal gefunden\n", s->packets, s->listened,
             s->skipped, s->locks);
    say(text);
    snprintf(text, sizeof(text),
             "INFO Periode %" PRId32 ".%02" PRId32 " us, Ablage %" PRId32 " Hz, Verstaerkung %" PRId32 ", Pegel %" PRId32
             ", korrigiert %" PRId32 " Bit\n",
             s->period_q8 >> 8, (s->period_q8 & 255) * 100 / 256, s->cfo_hz, s->gain, s->level, s->fixed);
    say(text);
}

static void learn(void) {
    link_key_t fresh;
    unsigned channel;
    known = false;
    say("LERNEN sucht, Fernbedienung einschalten und danebenlegen\n");
    if (link_learn(&fresh, &channel, step)) {
        key = fresh;
        char text[96];
        snprintf(text, sizeof(text), "LERNEN gefunden auf Kanal %u%s\n", channel, store(true) ? "" : ", aber nicht gespeichert");
        known = true;
        say(text);
        info();
    } else
        load();
}

static void trace_line(unsigned channel, int64_t at_q8, unsigned gain, const af_sync_t *s, const af_packet_t *p) {
    char text[100];
    snprintf(text, sizeof(text), "T %u %" PRId64 " %" PRId32 " %u %" PRId32 " %" PRId32 " %d\n", channel, at_q8, s->at, gain, s->cfo, s->quality,
             p ? p->data[0] : -1);
    say(text);
}
static void trace(unsigned gain, unsigned channel) {
    const bool was = known;
    known = false; /* keine K-Zeilen dazwischen */
    radio_gain(gain);
    if (channel) link_trace(channel, 1500000, step, trace_line);
    for (unsigned i = 0; !channel && i < AF_HOPS && !command[0]; i++) link_trace(key.hop[i], 1500000, step, trace_line);
    say("TAKT fertig\n");
    known = was;
}

static void raw(unsigned channel) {
    bool with_sync = false;
    drain();
    head = tail = 0;
    const unsigned n = link_raw(channel, &with_sync);
    char text[64];
    const int size = snprintf(text, sizeof(text), "\nROH %u %u %d\n", channel, n, with_sync);
    if (send_all((const uint8_t *)text, (size_t)size)) send_all((const uint8_t *)RADIO_IQ, 4 * n);
}

void app_main(void) {
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    gpio_set_direction(LED, GPIO_MODE_OUTPUT);
    gpio_set_level(LED, 1);
    gpio_set_direction(BUTTON, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON, GPIO_PULLUP_ONLY);
    radio_init();
    esp_log_level_set("*", ESP_LOG_NONE); /* ab hier gehört USB der Ausgabe */
    af_init();
    load();
    for (;;) {
        char now[sizeof(command)];
        unsigned channel = 0, gain = ~0u;
        strcpy(now, command);
        command[0] = 0;
        if (sscanf(now, "TAKT %u %u", &gain, &channel) >= 1 && gain <= RADIO_GAIN_MAX && known)
            trace(gain, channel);
        else if (!strcmp(now, "VERGISS")) {
            say(store(false) ? "OK\n" : "FEHLER\n");
            known = false;
        } else if (sscanf(now, "ROH %u %u", &channel, &gain) >= 1 && channel <= 164) {
            if (gain <= RADIO_GAIN_MAX) radio_gain(gain);
            raw(channel);
        } else if (now[0] && strcmp(now, "LERNEN"))
            say("FEHLER unbekannter Befehl\n");
        if (!strcmp(now, "LERNEN") || !known) learn();
        if (known && !command[0]) link_run(&key, step);
    }
}
