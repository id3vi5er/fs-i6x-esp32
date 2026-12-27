# FS-i6X mit einem nackten ESP32-C3

Ein ESP32-C3 SuperMini empfängt die FlySky FS-i6X mit OpenI6X direkt, **ohne Empfänger und ohne zusätzlichen Funkchip**,
und schickt Telemetrie an ihre Anzeige zurück.

Der C3 schneidet rohe I/Q-Samples im 2,4-GHz-Band mit und dekodiert das Protokoll AFHDS 2A in Software. Für die
Antwort stellt er den Tongenerator seines Funkteils im Bittakt um.

| Gemessen an der echten Fernbedienung | |
|---|---|
| Kanäle | 14 |
| Empfang | etwa 129 Pakete je Sekunde, in der ganzen Wohnung |
| Fernbedienung aus | nach 0,28 s als ungültig gemeldet |
| Telemetrie | 29 Antworten je Sekunde, Sensorsuche der Fernbedienung findet sie |

> [!WARNING]
> Versuchsaufbau. Reichweite im Freien und Reichweite der Telemetrie sind nicht gemessen. Nichts damit steuern, was
> fliegt oder Schaden anrichten kann. Die Firmware nutzt undokumentierte Funktionen des ESP32-C3.

## Benutzen

Gebraucht werden ein ESP32-C3 SuperMini, [PlatformIO](https://platformio.org) und für die Anzeige Python mit `pyserial`.

```powershell
pio run -d firmware -t upload --upload-port COMx
python tools\anzeige.py COMx
```

Fernbedienung einschalten, danebenlegen, fertig. Binden ist mit OpenI6X nicht nötig: Der C3 sucht von selbst, merkt sich den Sender und
verbindet sich danach immer wieder. Die blaue LED leuchtet, solange gültige Kanalwerte kommen.

Befehle über USB:

| Befehl | |
|---|---|
| `INFO` | Paketzahlen, Takt, Pegel, Antworten |
| `LERNEN` | neuen Sender suchen (auch: BOOT-Taste 1 s halten) |
| `VERGISS` | gemerkten Sender löschen |
| `WERT 0 1234` | Messwert an die Fernbedienung senden, hier A1 = 12,34 V |
| `ANTWORT AUS` | nur empfangen. Nötig, wenn auch ein echter Empfänger antwortet |

Laufende Ausgabe, 50-mal je Sekunde: `K <us> <gültig> <Qualität %> <14 Kanalwerte in us>`. Bei `gültig` = 0 bleiben die
letzten Werte stehen, ein Fahrzeug muss dann selbst anhalten.

## Grenzen

- Kein WLAN oder Bluetooth auf demselben C3, der Funkteil ist belegt.
- Der Prozessor ist weitgehend ausgelastet. Für größere Projekte besser ein C3 nur als Empfänger.
- Die Kanäle kommen bisher nur über USB heraus, CRSF oder iBUS fehlt noch.

## Aufbau

| | |
|---|---|
| `firmware/src/afhds2a.c` | Dekoder und Kodierer, reines C |
| `firmware/src/link.c` | anlernen, Kanalsprüngen folgen, Verstärkung regeln, antworten |
| `firmware/src/radio_c3.c` | Mitschnitt und Senden mit dem Funkteil |
| `test/` | Simulation am PC (gcc und numpy): `python test\sim.py`, `python test\sim_link.py` |
| [PLAN.md](PLAN.md) | Stand, Messwerte, nächste Schritte, private Adressen |
| [PROTOKOLL.md](PROTOKOLL.md) | AFHDS 2A im Einzelnen |

## Herkunft und Lizenz

GPL-3.0-or-later, siehe [LICENSE](LICENSE). Baut auf diesen Projekten auf:

- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) und [ChiplessLRS](https://github.com/HoarderSam/ChiplessLRS): Rohdaten-Mitschnitt und Senden mit dem ESP32
- [TinyHawkFlyskyRx](https://github.com/nepeee/tinyhawkflyskyrx), [DIY-Multiprotocol-TX-Module](https://github.com/pascallanger/DIY-Multiprotocol-TX-Module) und [OpenI6X](https://github.com/OpenI6X/opentx): Protokoll
