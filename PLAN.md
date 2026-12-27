# FS-i6X mit einem nackten ESP32-C3 empfangen

Ziel: Der ESP32 versteht die FlySky FS-i6X (vermutlich mit OpenI6X) direkt, ohne Empfänger und ohne
zusätzlichen Funkchip. Er schneidet rohe I/Q-Samples im 2,4-GHz-Band mit und dekodiert AFHDS 2A in Software.
Das Protokoll steht in [PROTOKOLL.md](PROTOKOLL.md).

## Stand 27.12.2026

**Stufe 1 läuft:** Ein C3 SuperMini empfängt die echte Fernbedienung und gibt alle 14 Kanäle aus.

Gemessen, Fernbedienung nahe am C3, 45 s am Stück:

| | |
|---|---|
| Pakete angekommen | 5922 von 5939 abgehörten (99,7 %), kein Ausfall |
| Aktualisierungen | etwa 130 je Sekunde, es wird nur jedes zweite Paket abgehört |
| Takt der Fernbedienung | 3860,0 µs |
| Frequenzablage | etwa -28 kHz |
| Abstimmen / Dekodieren | höchstens 1,1 ms / 3,4 ms |
| Sprungtabelle | aus der Sender-ID berechnet und bestätigt |

Rundgang durch die Wohnung (C3 mit Platinenantenne am PC):

| | |
|---|---|
| direkt daneben | 2574 von 2575 Paketen (100,0 %) |
| Hinweg | 3264 von 3300 (98,9 %) |
| Rückweg | 1923 von 1981 (97,1 %) |
| schwächstes Signal | knapp 50 dB unter dem direkt daneben, Verstärkung höchstens 52 von 76 |
| Fernbedienung ausgeschaltet (2-mal) | nach 0,28 s als ungültig gemeldet, letzte Werte bleiben stehen |
| wieder eingeschaltet | verbindet sich von selbst |

Die Reichweitengrenze wurde dabei nicht erreicht. Offen: Entfernungen, Reichweite im Freien, Zuordnung der
Kanäle gegen die Anzeige der Fernbedienung.

### Telemetrie zur Fernbedienung

Der C3 sendet mit dem Tongenerator seines Funkteils (FSK, etwa 20 dB unter voller Leistung). Er antwortet in dem Platz, den er
ohnehin nicht abhört, deshalb kostet das kaum Empfang. Ob die Antwort ankommt, misst er selbst: Bei jeder
16. Antwort fragt er mit 0xFC nach den Einstellungen, die Fernbedienung schickt dann als nächstes ein Paket vom Typ 0xAA.

Abstand der Antwort (Kennung zu Kennung), je etwa 2,6 s, Fernbedienung in der Nähe:

| Abstand | beantwortet |
|---|---|
| 1300 µs | 0 von 27 |
| 1350 µs | 4 von 50 |
| **1400 µs** | **115 von 117** |
| 1450 µs | 104 von 128 |
| 1500 µs | 89 von 130 |
| 1600 µs | 87 von 131 |
| ab 1750 µs | 0 |

Im Normalbetrieb über 20 s: 29 Antworten je Sekunde, 34 von 37 Rückfragen beantwortet, dabei weiter 129 Pakete je
Sekunde empfangen (98,8 %). Eigene Werte: `link_sensor()` oder über USB `WERT 0 1234` (A1 = 12,34 V).
Der gesendete Pegel in dBm ist nur grob geschätzt. Reichweite des Rückkanals und die abgestrahlte Leistung sind ungemessen.
Läuft ein echter Empfänger an derselben Fernbedienung, vorher `ANTWORT AUS` senden, sonst antworten beide gleichzeitig.

### Verstärkung

Die Verstärkungsregelung des WLAN-Teils taugt hier nicht: Bei einem starken fremden Signal springt sie alle
20 µs um und zerstört dabei jedes Mal ein bis zwei Bits. Damit kamen nur 58 von 1361 Paketen an. Deshalb setzt
`radio_gain()` eine feste Stufe (0 bis 76, etwa 1 dB je Schritt), und `regulate()` in `link.c` hält die Amplitude
am Wandler zwischen 70 und 140 von 511. Zum Suchen werden 30, 54 und 76 reihum probiert.

### Weitere Beobachtungen

- Abstimmen, Mitschnitt und Dekodieren passen zusammen nicht in einen Platz von 3,86 ms. Darum jedes zweite
  Paket, und damit nur 8 der 16 Kanäle.
- Auf Kanal 80 und 160 (2440 und 2480 MHz) liegt eine schwache Linie, sehr wahrscheinlich Oberwellen des
  40-MHz-Quarzes. Sie könnte die Reichweite auf diesen Kanälen verringern.

### Simulation

`test/sim.py` prüft den Dekoder, `test/sim_link.py` Anlernen, Einrasten, Verstärkung und Kanalsprünge. Ab 10 dB
Eb/N0 kommen alle Pakete an, bei 8 dB 95 %. In 800 Aufnahmen mit reinem Rauschen kein falsches Paket. Einrasten
meist nach 0,1 bis 0,3 s, je nach Rechenzeit längstens etwa 1,2 s. Ausfall wird nach 0,25 s gemeldet.

## Stufen

1. Empfang auf echter Hardware: läuft, in der ganzen Wohnung. Offen ist die Reichweite im Freien.
2. Ausgabe für andere Projekte: CRSF, iBUS oder PWM; oder Einbau in ein Fahrzeug
3. Telemetrie zurück zur Fernbedienung: **läuft** (siehe oben). Die Sensorsuche der Fernbedienung findet A1 und zeigt den
   Testwert 12,34 V. Offen: Reichweite des Rückkanals, echte Messwerte statt Testwert.

## Inbetriebnahme

Gebraucht wird ein ESP32-C3 SuperMini, sonst nichts.

```powershell
pio run -d firmware -t upload --upload-port COMx
```

Danach `python tools\anzeige.py COMx`. Fernbedienung einschalten: Der C3 sucht von selbst, solange er noch
keinen Sender kennt. Danach merkt er ihn sich. Neu anlernen: Befehl `LERNEN` oder BOOT 1 s halten.
Die blaue LED leuchtet, solange gültige Kanalwerte kommen.

**Vor dem Flashen den COM-Port prüfen.** Der Home Assistant Voice PE meldet sich mit derselben
USB-Kennung (303A:1001) wie ein C3.

Zur Fehlersuche: `INFO` zeigt Paketzahlen, Takt und Pegel. `TAKT 30` hört jeden Sprungkanal mit fester
Verstärkung ab und meldet jede Kennung. `ROH 36 d.npy 30` speichert Rohdaten.

## Grenzen

- Beim Senden strahlt der C3 zusätzlich einen schwächeren Träger 4 MHz unter dem Kanal ab.
- WLAN und Bluetooth gehen auf demselben C3 nicht gleichzeitig, der Funkteil ist belegt.
- Der einzige Kern des C3 ist weitgehend beschäftigt. Mitschnitte sperren die Interrupts bis zu 2 ms.
  Für ein Projekt mit eigener Rechenlast besser ein C3 nur als Empfänger, der die Kanäle seriell weitergibt.
- Reichweite unbekannt. Ein echter Empfänger ist sehr wahrscheinlich empfindlicher. Nichts, was fliegt oder
  Schaden anrichten kann, damit steuern, bevor Reichweite und Failsafe gemessen sind.
- Die Kanalwerte sind nur gültig, solange `link_alive()` wahr ist.

## Private Adressen

Der Rohdaten-Mitschnitt nutzt undokumentierte Register und Funktionen aus `libphy.a` und dem ROM
(Liste am Anfang von `radio_c3.c`). Verwendet werden:

- Register `0x600c1020` (wem der SRAM-Block gehört), `0x60033d5c/60/90` (Mitschnitt)
- Senden: `txcal_debuge_mode`, `txcal_work_mode`, `start_tx_tone_step`, `rom_set_txcap_reg`, `phy_param + 344`, Register `0x60006040/50`
- `phy_force_rx_gain` (Register `0x6001c02c`), `phy_set_freq`, `stop_tx_tone`, `rom_pbus_*`, `rom_set_rxclk_en`, `rom1_chip_i2c_*`
- fester Speicher `0x3fca0000` bis `0x3fcc0000`. `sram_guard.ld` bricht den Bau ab, falls das Programm hineinragt.

Gebaut mit ESP-IDF 5.5.3 (`espressif32@6.13.0`). Bei einer anderen Version müssen Namen und Verhalten dieser
Funktionen neu gegen die Vorbilder verglichen werden. Die Neukalibrierung von DC und I/Q aus ChiplessLRS ist
bewusst weggelassen: Sie braucht feste Stellen in `phy_param`, und der Gleichanteil liegt hier ohnehin 4 MHz
neben dem Signal.

## Tests

```powershell
python test\sim.py
python test\sim_link.py
```

Beide brauchen gcc und numpy und laufen wenige Sekunden. Beim Schreiben gefundene Fehler, die sie jetzt abdecken:
Die Kennung ähnelt der Präambel (25 Bit zu früh nur 4 Bitfehler). Telemetrie eines echten Empfängers trägt
dieselbe Sender-ID und wurde anfangs für die Fernbedienung gehalten. Suchtakt und Sprungumlauf konnten sich
dauerhaft verfehlen. Direkt neben dem Sender schlagen Pakete von Nachbarkanälen durch.
