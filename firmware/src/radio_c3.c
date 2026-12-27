/* Siehe radio.h.  SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Der Weg zu den Rohdaten ist nicht dokumentiert. Register, Reihenfolge und das Verfahren mit zwei
 * Speicherhälften stammen aus ESP-SDR (ESPARGOS), ChiplessLRS (HoarderSam) und dem ESP32-C3 reader
 * von misaelzapata, alle GPL-3.0. Hier gekürzt auf das, was ein Schmalbandempfänger braucht. */
#include "radio.h"

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_event.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "heap_memory_layout.h"
#include "soc/soc.h"

/* Diesen Block (128 KiB) beschreibt die Mitschnitt-Hardware, der Heap muss ihn meiden. */
SOC_RESERVE_MEMORY_REGION(0x3fca0000, 0x3fcc0000, c3_rf_dump);

extern void phy_set_freq(unsigned mhz, int khz);
extern void phy_force_rx_gain(unsigned force, unsigned index);
extern void stop_tx_tone(unsigned);
extern void txcal_debuge_mode(void);
extern void txcal_work_mode(void);
extern void start_tx_tone_step(int, int, int, int, int, int);
extern void rom_set_txcap_reg(const uint8_t *table, unsigned wifi_channel);
extern uint8_t phy_param[];
extern void rom_pbus_workmode(void);
extern void rom_pbus_xpd_rx_on(unsigned);
extern void rom_pbus_xpd_tx_off(void);
extern void rom_set_rxclk_en(unsigned);
extern unsigned rom1_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom1_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);

#define TONE        0x60006040u /* Schritt / 4 in Bit 0-9, Ein in Bit 18 */
#define TONE_LOW    0x60006050u /* Schritt % 4 */
#define TONE_ON     (1u << 18)
#define TONE_FINE   (1u << 29)
#define ATTENUATION 80          /* in 1/4 dB unter voller Leistung */
#define SRAM_OWNER  0x600c1020u
#define DUMP_LANES  0x60033d90u
#define DUMP_CTRL   0x60033d5cu
#define DUMP_INDEX  0x60033d60u
#define HALF        16384u
#define SWITCH_AT   15800u /* 36 us vor dem Überlauf des Rings */
#define MARK        0xa5c33c5au
#define FILTER_CODE 56u    /* Analogfilter etwa 16 MHz breit; 63 wäre das schmalste mit 14 MHz */
#define SETTLE_US   250

static unsigned gain = RADIO_GAIN_MAX;

/* Die Stufe wird mit der steigenden Flanke übernommen, die einen anderen Takt kreuzt. */
void radio_gain(unsigned index) {
    gain = index;
    phy_force_rx_gain(0, gain);
    esp_rom_delay_us(2);
    phy_force_rx_gain(1, gain);
    esp_rom_delay_us(2);
}

void radio_init(void) {
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    const wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
    stop_tx_tone(1);
    radio_tune(26);
    for (unsigned j = 4; j < 6; j++)
        rom1_chip_i2c_writeReg(0x67, 1, j, (rom1_chip_i2c_readReg(0x67, 1, j) & ~63u) | FILTER_CODE);
    esp_rom_delay_us(3000);
}

static unsigned tuned;
void radio_tune(unsigned channel) {
    tuned = channel;
    const unsigned khz = 2396000 + 500 * channel;
    phy_set_freq(khz / 1000, (int)(khz % 1000));
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    radio_gain(gain); /* phy_set_freq schreibt die Tabelle neu */
    esp_rom_delay_us(SETTLE_US);
}

/* Der Chip kann keine Samples senden, hat aber zum Abgleich einen Tongenerator mit Schritten von 39,0625 kHz.
 * Der Prozessor stellt ihn laufend um: FSK ist nur ein Ton, der zwischen zwei Frequenzen wechselt. Was beim Runden
 * übrig bleibt, geht in den nächsten Schritt ein. Verfahren aus ChiplessLRS (lora_tx.h) und ESP-Transmit. */
static void IRAM_ATTR send(const uint8_t *bits, unsigned count, const int32_t want[2], uint32_t tone, uint32_t low, int64_t start_us) {
    const unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    while (esp_timer_get_time() < start_us) {}
    const uint32_t bit = 2 * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    uint32_t end = esp_cpu_get_cycle_count();
    int32_t rest = 0;
    for (unsigned i = 0; i < count; i++) {
        const int32_t f = want[bits[i / 8] >> (7 - i % 8) & 1];
        end += bit;
        do {
            const int32_t step = (f + rest + 32768) >> 16;
            rest += f - step * 65536;
            REG_WRITE(TONE_LOW, low | (step & 3));
            REG_WRITE(TONE, tone | TONE_ON | (step >> 2 & 1023));
        } while ((int32_t)(esp_cpu_get_cycle_count() - end) < 0);
    }
    REG_WRITE(TONE, tone);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
}
bool radio_transmit(const uint8_t *bits, unsigned count, int32_t cfo_hz, int64_t start_us) {
    /* 4 MHz über dem Oszillator, in 1/65536 Schritten */
    const int32_t centre = 6710886 + cfo_hz * 1718 / 1024, deviation = 312056;
    const int32_t want[2] = {centre - deviation, centre + deviation};
    const unsigned mhz = 2400 + tuned / 2, wifi = mhz < 2412 ? 1 : (mhz - 2407) / 5;
    txcal_debuge_mode();
    /* Endstufe auf diesen Kanal abstimmen, die Tabelle hat die PHY beim Start gemessen. */
    rom_set_txcap_reg(phy_param + 344, wifi > 13 ? 13 : wifi);
    int attenuation = ATTENUATION - (int)(REG_READ(0x60006004) & 255) + 40;
    if (attenuation < ATTENUATION) attenuation = ATTENUATION;
    if (attenuation > 127) attenuation = 127;
    start_tx_tone_step(1, 0, attenuation, 0, 0, 0);
    const uint32_t tone = REG_READ(TONE) & ~(1023u | TONE_ON), low = REG_READ(TONE_LOW) & ~3u;
    REG_WRITE(TONE, tone);
    const bool ready = (tone & TONE_FINE) && esp_timer_get_time() < start_us;
    if (ready) send(bits, count, want, tone, low, start_us);
    txcal_work_mode();
    return ready;
}

/* Die Hardware schreibt einen Ring von 16384 Samples in die untere Hälfte. Kurz vor dem Überlauf
 * wird sie auf die obere Hälfte umgelenkt. Solange kann der Prozessor den Block nicht lesen. */
void IRAM_ATTR radio_capture(unsigned pairs, radio_capture_t *c) {
    uint32_t *const iq = (uint32_t *)RADIO_IQ;
    if (pairs > RADIO_MAX) pairs = RADIO_MAX;
    const uint32_t ctrl = 1u << 16 | HALF | 1u << 17; /* 16 MS/s, Ring */
    const uint32_t limit = (pairs / 16 + 200) * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    const bool both = pairs > SWITCH_AT - 100;
    bool timeout = false;
    if (both)
        for (unsigned i = SWITCH_AT - 100; i < HALF; i++) iq[i] = iq[i + HALF] = MARK;
    const unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    const uint32_t owner = REG_READ(SRAM_OWNER), lower = (owner & ~15u) | 2u;
    REG_WRITE(DUMP_CTRL, 0);
    REG_WRITE(DUMP_LANES, 1u << 6 | 2u << 12 | 3u << 18);
    REG_WRITE(SRAM_OWNER, lower);
    (void)REG_READ(SRAM_OWNER);
    REG_WRITE(DUMP_CTRL, ctrl | 1u << 18);
    REG_WRITE(DUMP_CTRL, ctrl);
    const uint32_t begin = esp_cpu_get_cycle_count();
    REG_WRITE(DUMP_CTRL, ctrl | 1u << 31);
    c->start_us = esp_timer_get_time();
    const unsigned first = both ? SWITCH_AT : pairs;
    unsigned at;
    do at = REG_READ(DUMP_INDEX) & (HALF - 1);
    while (at < first && !(timeout = esp_cpu_get_cycle_count() - begin > limit));
    if (both) {
        REG_WRITE(SRAM_OWNER, lower | 8u);
        unsigned previous = at;
        bool wrapped = false;
        while (!timeout) {
            at = REG_READ(DUMP_INDEX) & (HALF - 1);
            if (at < previous) wrapped = true;
            if (wrapped && at + HALF >= pairs) break;
            previous = at;
            timeout = esp_cpu_get_cycle_count() - begin > limit;
        }
    }
    REG_WRITE(DUMP_CTRL, 0);
    REG_WRITE(SRAM_OWNER, owner);
    (void)REG_READ(SRAM_OWNER);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    c->pairs = timeout ? 0 : pairs;
    if (!both || timeout) return;
    /* Das Ende der unteren Hälfte steht ab der Umschaltstelle in der oberen. */
    unsigned i = SWITCH_AT - 100;
    while (i < HALF && iq[i] != MARK) i++;
    for (; i < HALF; i++) {
        if (iq[i + HALF] == MARK) c->pairs = 0;
        iq[i] = iq[i + HALF];
    }
}
