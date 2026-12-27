# AFHDS 2A, so wie die FS-i6X sendet

Zusammengetragen aus den Quellen unten. An der eigenen Fernbedienung bestätigt: Modulation, Kennung, Kodierung,
Prüfsumme, Sprungtabelle, Takt und Kanalwerte. Ebenso die Rückfrage 0xFC
und damit das Zuhörfenster. Nicht nachgemessen: Binden, Typ 0xAC.

## Funk

| | |
|---|---|
| Funkchip im Sender | A7105 |
| Modulation | 2-FSK, 500 kbit/s, Hub ±186 kHz |
| Kanal n | 2400 + n/2 MHz, n = 1 bis 164 |
| Takt | ein Paket je Platz: FlySky 3850 µs, OpenI6X laut Quelltext 3855,375 µs, an der eigenen Fernbedienung gemessen 3860,0 µs |
| Sprünge | 16 Kanäle reihum, ein Umlauf 61,7 ms |
| Bindekanäle | 13 (0x0d) und 140 (0x8c) |

## Rahmen

Präambel 1010…, Kennung `54 75 C5 2A` (höchstes Bit zuerst), dann 38 Byte und CRC16.
CRC: Polynom 0x1021, Startwert 0x1D0F, High-Byte zuerst. Alles nach der Kennung ist Hamming (7,4)
kodiert, Nibble für Nibble: 80 · 7 = 560 Bit. Ein Paket dauert etwa 1,25 ms.

## Inhalt

| Byte | |
|---|---|
| 0 | Typ |
| 1–4 | Sender-ID |
| 5–8 | Empfänger-ID |
| ab 9 | bei Typ 0x58 und 0x56: 14 Kanäle, je 2 Byte Little Endian, Wert in µs (untere 12 Bit) |

| Typ | Richtung | |
|---|---|---|
| 0x58 | Sender | Knüppelwerte |
| 0x56 | Sender | Failsafe-Werte, **keine** aktuellen Knüppel |
| 0xAA | Sender | Einstellungen des Empfängers |
| 0xBB, 0xBC | Sender | Binden, Sprungtabelle in Byte 11–26 |
| 0xAA | Empfänger | Telemetrie: Sensor, Instanz, 2 Byte Wert |
| 0xAC | Empfänger | Telemetrie mit 4 Byte je Wert |

0xAA kommt aus beiden Richtungen mit derselben Sender-ID. Zum Einrasten taugen deshalb nur 0x58 und 0x56.

## Warum kein Binden nötig ist

OpenI6X berechnet die Sprungtabelle aus der Sender-ID, und die steht in jedem Paket. Ein einziges gehörtes
Paket genügt. Bei einer Firmware mit anderer Tabelle die Fernbedienung in den Bindemodus schalten: Dann steht
die Tabelle im Paket. Die Übertragung ist unverschlüsselt.

## Telemetrie zurück

Der Sender lauscht nach seinem Paket auf demselben Kanal. Die Antwort hat denselben Rahmen, Typ 0xAA, und muss seine
Sender-ID und die von ihm gesendete Empfänger-ID enthalten. An der eigenen Fernbedienung gemessen: Kennung der
Antwort 1400 µs nach der Kennung ihres Pakets.

Ab Byte 9 bis zu 7 Sensoren zu je 4 Byte: ID, Instanz, Wert Little Endian. Danach 0xFF. Auswahl:

| ID | Anzeige in OpenI6X | Wert |
|---|---|---|
| 0x00 | A1 | V · 100 |
| 0x01 | Tmp1 | °C · 10 + 400 |
| 0x03 | A3 | V · 100 |
| 0x05 | Curr | A · 100 |
| 0xFC | RSSI | angezeigt wird 135 - Wert |
| 0xFE | Empfangsqualität | angezeigt wird 100 - Wert |

Steht 0xFC oder 0xFD an **erster** Stelle, ist es eine Rückfrage: Das nächste Paket der Fernbedienung ist dann vom Typ
0xAA (Einstellungen) oder 0x56 (Failsafe).

## Quellen

- OpenI6X (diese Datei: GPL-3.0), `radio/src/targets/flysky/AFHDS2A_a7105.cpp`: https://github.com/OpenI6X/opentx
- Multiprotocol (GPL-3.0), `AFHDS2A_a7105.ino`: https://github.com/pascallanger/DIY-Multiprotocol-TX-Module
- TinyHawk-Empfänger (GPL-3.0), Hamming, Kennung, CRC: https://github.com/nepeee/tinyhawkflyskyrx
- Mitschnitt auf dem ESP32: https://github.com/ESPARGOS/esp-sdr und https://github.com/HoarderSam/ChiplessLRS (beide GPL-3.0)
