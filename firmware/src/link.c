/* Siehe link.h.  SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Zeiten mit Endung _q8 sind us * 256. Ein "Platz" ist eine Sendezeit, alle 3,85 ms auf dem
 * nächsten der 16 Kanäle. Als Zeitpunkt eines Pakets gilt der Anfang seiner Kennung. */
#include "link.h"

#include <string.h>
#include "esp_timer.h"
#include "radio.h"

#define PERIOD_Q8     986976  /* 3855,375 us: OpenI6X teilt 48 MHz durch 3 * 61686 */
#define PERIOD_MIN_Q8 985000  /* 3847,7 us; FlySky selbst nimmt 3850 */
#define PERIOD_MAX_Q8 989700  /* 3866 us; an der eigenen Fernbedienung gemessen: 3860,0 */
#define LEAD_US       20      /* Mitschnitt beginnt so viel vor der Kennung */
#define PACKET_US     (AF_AFTER / 2)
#define LOST_US       300000  /* ohne Paket: neu suchen */
#define ALIVE_US      250000  /* ohne Kanalwerte: nicht mehr verwendbar */
#define TRIAL         12      /* Plätze, in denen sich ein neuer Fund bestätigen muss */
/* Kennung der Antwort nach der Kennung der Fernbedienung, deren Paket nach 1184 us endet. Gemessen: vor 1350 us hört sie
 * noch nicht zu, bei 1400 us beantwortet sie 98 %, ab 1450 us kostet die Antwort zunehmend das nächste eigene Paket. */
#define REPLY_US      1400
#define REPLY_SLACK   40      /* so viel später darf es werden, wenn die Rechenzeit knapp ist */
#define REPLY_EVERY   4       /* gehörte Pakete je Antwort */
#define ASK_EVERY     16      /* Antworten je Rückfrage */
#define SENSORS       5
#define VALUES        (RADIO_MAX / AF_DECIM)

link_state_t link_state;
bool link_reply = true, link_ask_always;
int link_reply_us = REPLY_US;
static struct { uint8_t id, instance, low, high; } sensor[SENSORS];
static unsigned sensors;
static af_c16 values[VALUES];
static uint8_t history[100], history_at;
static const uint8_t search_gains[3] = {30, 54, RADIO_GAIN_MAX}; /* zusammen von direkt daneben bis zur Reichweitengrenze */
static unsigned gain = 30;
static unsigned tune_mean = 500, startup_us = 60;

bool link_alive(void) {
    return link_state.channels_us && esp_timer_get_time() - link_state.channels_us < ALIVE_US;
}

bool link_sensor(uint8_t id, uint8_t instance, uint16_t value) {
    unsigned i = 0;
    while (i < sensors && (sensor[i].id != id || sensor[i].instance != instance)) i++;
    if (i == SENSORS) return false;
    sensor[i].id = id;
    sensor[i].instance = instance;
    sensor[i].low = value & 255;
    sensor[i].high = value >> 8;
    if (i == sensors) sensors++;
    return true;
}

static void tune(unsigned channel) {
    const int64_t begin = esp_timer_get_time();
    radio_tune(channel);
    const unsigned us = (unsigned)(esp_timer_get_time() - begin);
    if (us > link_state.tune_us) link_state.tune_us = us;
    tune_mean = (7 * tune_mean + us + 4) / 8;
}
static int64_t time_q8(const radio_capture_t *c, const af_sync_t *s) {
    return c->start_us * 256 + s->at * 128;
}
static void set_gain(int32_t index) {
    gain = index < 0 ? 0 : index > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : (unsigned)index;
    radio_gain(gain);
}
/* Amplitude am Wandler hinter der Kennung, Vollausschlag 511. */
static int32_t amplitude(uint32_t count, const af_sync_t *s) {
    uint32_t end = (uint32_t)(s->at + AF_AFTER), sum = 0, n = 0;
    if (end > count) end = count;
    for (uint32_t i = (uint32_t)s->at; i < end; i += 8, n++) {
        const int32_t a = values[i].re < 0 ? -values[i].re : values[i].re, b = values[i].im < 0 ? -values[i].im : values[i].im;
        sum += (uint32_t)(a > b ? a + b * 3 / 8 : b + a * 3 / 8);
    }
    return (int32_t)(sum / n / 16);
}
/* Auf 70 bis 140 regeln: genug über den Stufen des Wandlers, 11 dB Luft nach oben. Ein Schritt ist etwa 1 dB. */
static void regulate(int32_t level, int32_t most_up) {
    int32_t change = level > 400 ? -6 : 0; /* übersteuert, der wahre Pegel ist unbekannt */
    link_state.level = level;
    link_state.gain = (int32_t)gain;
    for (; level > 140; level -= level / 9) change--;
    for (; level < 70 && change < most_up; level += level / 8 + 1) change++;
    if (change) set_gain((int32_t)gain + change);
}
static bool from_transmitter(const af_packet_t *p) {
    return p->data[0] == 0x58 || p->data[0] == 0x56;
}
static bool binding(const af_packet_t *p) {
    return (p->data[0] == 0xbb || p->data[0] == 0xbc) && p->data[11] != 0xff;
}

/* Ein volles Fenster von 2 ms aufnehmen und die Kennung suchen, auch wenn das Paket abgeschnitten ist. */
static bool listen(unsigned max_errors, radio_capture_t *c, af_sync_t *s, uint32_t *count) {
    const int64_t begin = esp_timer_get_time();
    radio_capture(RADIO_MAX, c);
    if (!c->pairs) return false;
    *count = af_frontend(RADIO_IQ, c->pairs, values);
    /* Bei kleiner Verstärkung bleiben ohne Signal nur Wandlerstufen übrig, die manchmal wie eine Kennung aussehen. */
    const bool ok = af_sync(values, *count, 0, (int32_t)*count, max_errors, s) && amplitude(*count, s) >= 3;
    link_state.scan_us = (unsigned)(esp_timer_get_time() - begin);
    link_state.scans++;
    link_state.syncs += ok;
    return ok;
}

/* Das Paket empfangen, das um when_q8 herum erwartet wird. */
static bool receive(int64_t when_q8, int32_t window_us, bool (*step)(void), bool *stopped, af_packet_t *p, int64_t *at_q8) {
    const int64_t start = (when_q8 >> 8) - window_us - LEAD_US - startup_us;
    radio_capture_t c;
    af_sync_t s;
    do {
        if (!step()) {
            *stopped = true;
            return false;
        }
    } while (esp_timer_get_time() < start);
    const int64_t begin = esp_timer_get_time();
    radio_capture((unsigned)(2 * window_us + LEAD_US + PACKET_US + 10) * 16, &c);
    const int64_t done = esp_timer_get_time();
    const unsigned startup = (unsigned)(c.start_us - begin);
    if (startup < 300) startup_us = (7 * startup_us + startup + 4) / 8;
    if (!c.pairs) return false;
    const uint32_t count = af_frontend(RADIO_IQ, c.pairs, values);
    const int32_t middle = (int32_t)((when_q8 - c.start_us * 256) / 128);
    const bool ok = af_sync(values, count, middle - 2 * window_us, middle + 2 * window_us + 1, 6, &s) &&
                    af_decode(values, count, &s, p);
    const unsigned us = (unsigned)(esp_timer_get_time() - done);
    if (us > link_state.decode_us) link_state.decode_us = us;
    if (!ok) return false;
    *at_q8 = time_q8(&c, &s);
    regulate(amplitude(count, &s), 3);
    const int32_t cfo_hz = s.cfo * 3052 / 100;
    link_state.cfo_hz = link_state.packets ? link_state.cfo_hz + (cfo_hz - link_state.cfo_hz) / 8 : cfo_hz;
    link_state.fixed = p->fixed;
    return true;
}

/* Einen Kanal des Senders abhören, bis er dort vorbeikommt. Während des Auswertens ist der
 * Empfänger taub. Damit der Sender nicht jedes Mal in dieselbe Lücke fällt, liegen die
 * Mitschnitte in jedem der vier Umläufe um ein Viertel ihres Abstands später. */
static bool acquire(const link_key_t *key, unsigned slot, int64_t *when_q8, bool (*step)(void), bool *stopped) {
    tune(key->hop[slot]);
    const int64_t cycle = AF_HOPS * (int64_t)PERIOD_Q8 / 256, begin = esp_timer_get_time();
    int64_t start = begin, last = begin, spacing = 0; /* Abstand zweier Mitschnitte */
    for (unsigned round = 0;;) {
        int64_t now = esp_timer_get_time();
        if (now >= start + cycle) {
            if (++round == 4 || spacing <= 0) return false;
            const int64_t phase = begin + round * cycle + round * spacing / 4;
            start = phase + (now - phase + spacing - 1) / spacing * spacing;
            while ((now = esp_timer_get_time()) < start) {}
        } else if (now > last)
            spacing = now - last;
        last = now;
        radio_capture_t c;
        af_sync_t s;
        af_packet_t p;
        uint32_t count;
        if (!step()) {
            *stopped = true;
            return false;
        }
        if (!listen(3, &c, &s, &count)) continue;
        /* Ist das Paket ganz im Fenster, muss es vom richtigen Sender sein. */
        if (af_decode(values, count, &s, &p) && (!from_transmitter(&p) || memcmp(p.data + 1, key->id, 4))) continue;
        *when_q8 = time_q8(&c, &s);
        regulate(amplitude(count, &s), RADIO_GAIN_MAX);
        return true;
    }
}

/* 20 lg, auf 1 dB genau genug für eine Anzeige */
static int32_t decibel(int32_t v) {
    int32_t db = 0;
    for (; v >= 2; v = (v + 1) / 2) db += 6;
    return db;
}
/* Antwort auf das Paket, dessen Kennung um slot_q8 kommt. Dieses Paket selbst wird nicht empfangen: Seine Zeit
 * reicht sonst nicht. Die Fernbedienung hört danach bis kurz vor ihrem nächsten Paket zu. */
static bool reply(const uint8_t from[9], unsigned channel, int64_t slot_q8, bool ask) {
    static uint8_t data[AF_BYTES], bits[AF_AIR_BITS / 8];
    const int64_t planned = (slot_q8 >> 8) + link_reply_us - 64, earliest = esp_timer_get_time() + tune_mean + 160;
    const int64_t start = planned > earliest ? planned : earliest;
    if (start > planned + REPLY_SLACK) return false;
    memset(data, 0xff, sizeof(data));
    data[0] = 0xaa;
    memcpy(data + 1, from + 1, 8); /* seine ID und die des Empfängers, die er erwartet */
    if (ask)
        data[9] = 0xfc; /* "Einstellungen bitte": Das nächste Paket ist dann vom Typ 0xaa */
    else {
        const int32_t dbm = decibel(link_state.level) - link_state.gain - 52; /* grob, aus dem Rauschen geschätzt */
        const uint8_t own[8] = {0xfe, 0, (uint8_t)(100 - link_state.quality), 0, 0xfc, 0, (uint8_t)(dbm < -135 ? 135 : dbm > 0 ? 0 : -dbm), 0};
        memcpy(data + 9, own, sizeof(own));
        memcpy(data + 9 + sizeof(own), sensor, 4 * sensors);
    }
    data[AF_BYTES - 1] = 0;
    af_encode(data, bits);
    tune(channel);
    return radio_transmit(bits, AF_AIR_BITS, link_state.cfo_hz, start);
}

static void follow(const link_key_t *key, unsigned slot, int64_t when_q8, bool (*step)(void), bool *stopped) {
    int64_t heard = esp_timer_get_time();
    int32_t period_q8 = link_state.period_q8;
    unsigned due = 0; /* gehörte Pakete seit der letzten Antwort; eine verspätete wird beim nächsten nachgeholt */
    unsigned good = 0, missed = 0, since = 0; /* since: Plätze seit dem letzten Paket */
    uint8_t sender[9] = {0};
    bool asked = false; /* die letzte Antwort war eine Rückfrage */
    for (;;) {
        int32_t window;
        for (;;) { /* nächster Platz, der noch zu schaffen ist */
            slot = (slot + 1) % AF_HOPS;
            when_q8 += period_q8;
            since++;
            window = good < 8 ? 25 + 6 * (int32_t)since : 10 + (int32_t)since;
            if (window > 200) window = 200;
            const int64_t start = (when_q8 >> 8) - window - LEAD_US - startup_us;
            if (start - (int64_t)tune_mean - 20 > esp_timer_get_time()) break;
            link_state.skipped++;
        }
        tune(key->hop[slot]);
        af_packet_t p;
        int64_t at_q8;
        bool ok = receive(when_q8, window, step, stopped, &p, &at_q8);
        if (*stopped) return;
        ok = ok && !memcmp(p.data + 1, key->id, 4) && 
             /* 0xaa schickt auch ein Empfänger als Telemetrie: gilt erst, wenn der Takt des Senders feststeht */
             (from_transmitter(&p) || (good && p.data[0] == 0xaa));
        link_state.listened++;
        link_state.quality = (uint8_t)(link_state.quality + ok - history[history_at]);
        history[history_at] = ok;
        history_at = (uint8_t)((history_at + 1) % sizeof(history));
        const int64_t now = esp_timer_get_time();
        if (!ok) {
            missed++;
            if (good) set_gain((int32_t)gain + 1); /* vielleicht zu leise geworden */
            /* Wenige Treffer können auch vom Nachbarkanal durchgeschlagen sein. */
            if ((good < 4 && missed >= TRIAL) || now - heard > LOST_US) return;
            continue;
        }
        if (asked && since == 2 && p.data[0] == 0xaa) link_state.confirmed++;
        asked = false;
        const int32_t error = (int32_t)(at_q8 - when_q8);
        if (good) {
            period_q8 += error / (int32_t)((good < 8 ? 2 : 16) * since);
            if (period_q8 < PERIOD_MIN_Q8) period_q8 = PERIOD_MIN_Q8;
            if (period_q8 > PERIOD_MAX_Q8) period_q8 = PERIOD_MAX_Q8;
        } else
            link_state.locks++;
        when_q8 += good < 8 ? error : error / 2;
        good++;
        missed = since = 0;
        heard = now;
        link_state.locked = true;
        link_state.packets++;
        link_state.period_q8 = period_q8;
        link_state.heard_us = now;
        if (p.data[0] == 0x58) { /* 0x56 enthält Failsafe-Werte, keine Knüppel */
            af_channels(p.data, link_state.channel);
            link_state.channels_us = now;
            memcpy(sender, p.data, sizeof(sender));
        }
        due++;
        if (link_reply && sender[0] && good >= 8 && due >= (link_ask_always ? 2 : REPLY_EVERY)) {
            const bool ask = link_ask_always || link_state.replies % ASK_EVERY == ASK_EVERY - 1;
            if (reply(sender, key->hop[(slot + 1) % AF_HOPS], when_q8 + period_q8, ask)) {
                link_state.replies++;
                link_state.asked += ask;
                asked = ask;
                due = 0;
            } else
                link_state.late++;
        }
    }
}

void link_run(const link_key_t *key, bool (*step)(void)) {
    bool stopped = false;
    memset(&link_state, 0, sizeof(link_state));
    memset(history, 0, sizeof(history));
    link_state.period_q8 = PERIOD_Q8;
    unsigned known_gain = gain;
    for (unsigned slot = 0, n = 0; !stopped; slot = (slot + 5) % AF_HOPS, n++) {
        int64_t when_q8;
        set_gain(n % 4 ? search_gains[n % 4 - 1] : (int32_t)known_gain);
        if (acquire(key, slot, &when_q8, step, &stopped)) {
            const unsigned before = link_state.packets;
            follow(key, slot, when_q8, step, &stopped);
            if (link_state.packets != before) {
                known_gain = (unsigned)link_state.gain;
                n = UINT32_MAX; /* wieder mit der letzten guten Verstärkung beginnen */
            }
        }
        link_state.locked = false;
    }
}

/* Auf diesem Kanal wurde um when_q8 etwas gehört: ein vollständiges Paket holen. */
static bool complete(int64_t when_q8, bool (*step)(void), bool *stopped, af_packet_t *p) {
    int64_t at_q8;
    for (unsigned round = 1; round <= 4 && !*stopped; round++)
        if (receive(when_q8 + (int64_t)round * AF_HOPS * PERIOD_Q8, 40 + 60 * (int32_t)round, step, stopped, p, &at_q8)) return true;
    return false;
}

bool link_learn(link_key_t *key, unsigned *found_channel, bool (*step)(void)) {
    bool stopped = false;
    /* 0 und 1: Kanäle des Bindemodus. Sie kommen nach je 16 anderen wieder dran. */
    for (unsigned n = 0, plain = 0; !stopped; n++) {
        const unsigned channel = n % 18 == 0 ? 0x0d : n % 18 == 1 ? 0x8c : 1 + plain++ % 164;
        const int64_t end = esp_timer_get_time() + AF_HOPS * (PERIOD_Q8 >> 8) + 3000;
        set_gain(search_gains[(n + n / 182) % 3]); /* jeder Kanal ist nach drei Durchgängen mit allen gehört */
        tune(channel);
        while (!stopped && esp_timer_get_time() < end) {
            radio_capture_t c;
            af_sync_t s;
            af_packet_t p;
            uint32_t count;
            if (!step()) return false;
            if (!listen(3, &c, &s, &count)) continue;
            bool ok = af_decode(values, count, &s, &p);
            if (!ok && channel != 0x0d && channel != 0x8c) ok = complete(time_q8(&c, &s), step, &stopped, &p);
            if (!ok) continue;
            if (binding(&p))
                memcpy(key->hop, p.data + 11, AF_HOPS);
            else if (from_transmitter(&p)) {
                af_hop_table(p.data + 1, key->hop);
                if (!memchr(key->hop, (int)channel, AF_HOPS)) continue; /* andere Firmware: nur im Bindemodus */
            } else
                continue;
            memcpy(key->id, p.data + 1, 4);
            *found_channel = channel;
            return true;
        }
    }
    return false;
}

void link_trace(unsigned channel, int64_t us, bool (*step)(void),
                void (*report)(unsigned channel, int64_t at_q8, unsigned gain, const af_sync_t *s, const af_packet_t *p)) {
    tune(channel);
    const int64_t end = esp_timer_get_time() + us;
    while (step() && esp_timer_get_time() < end) {
        radio_capture_t c;
        af_sync_t s;
        af_packet_t p;
        uint32_t count;
        if (!listen(3, &c, &s, &count)) continue;
        const unsigned gain = RADIO_IQ[c.pairs / 2] >> 20 & 255;
        report(channel, time_q8(&c, &s), gain, &s, af_decode(values, count, &s, &p) ? &p : NULL);
    }
}

unsigned link_raw(unsigned channel, bool *with_sync) {
    const int64_t begin = esp_timer_get_time();
    radio_capture_t c = {0};
    uint32_t peak = 0;
    tune(channel);
    /* 1,5 s auf eine Kennung achten und nebenbei den stärksten Pegel merken, dann den nächsten
     * ähnlich starken Mitschnitt nehmen. So gibt es auch dann Daten, wenn die Kennung nie passt. */
    while (esp_timer_get_time() - begin < 3000000) {
        af_sync_t s;
        uint32_t count;
        *with_sync = listen(3, &c, &s, &count) && s.at + AF_AFTER < (int32_t)count;
        if (*with_sync) return c.pairs;
        if (!c.pairs) continue;
        uint32_t sum = 0;
        for (uint32_t i = 0; i < count; i++) {
            const int32_t a = values[i].re, b = values[i].im;
            sum += (uint32_t)((a < 0 ? -a : a) + (b < 0 ? -b : b));
        }
        if (esp_timer_get_time() - begin < 1500000) {
            if (sum > peak) peak = sum;
        } else if (sum > peak / 10 * 8)
            break;
    }
    return c.pairs;
}
