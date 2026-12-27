"""Zeigt die Knüppel und Schalter der FS-i6X live an oder speichert Rohdaten.

  python anzeige.py COM5              Live-Balken, Strg+C beendet
  python anzeige.py COM5 INFO         Befehl senden, Antwort 2 s lang zeigen (auch LERNEN, VERGISS)
  python anzeige.py COM5 ROH 13 d.npy Rohdaten von Kanal 13 speichern (uint32, 16 MS/s),
                                      dahinter wahlweise die Verstärkung 0 bis 76
"""
import re
import sys
import time

import serial


def balken(us):
    n = max(0, min(20, round((us - 1000) / 50)))
    return "#" * n + "." * (20 - n)


def live(port):
    print("\x1b[2J", end="")
    meldung = ""
    while True:
        z = port.readline().decode("ascii", "replace").strip()
        if not z.startswith("K "):
            if z:
                meldung = z
                print(f"\x1b[18;1H{meldung[:150]:<150}", flush=True)
            continue
        f = z.split()
        if len(f) != 18:
            continue
        print(f"\x1b[1;1H{'VERBUNDEN' if f[2] == '1' else 'KEIN SIGNAL':<12} Qualitaet {f[3]:>3} %   ")
        for i, v in enumerate(map(int, f[4:])):
            print(f"  Kanal {i + 1:2d}  {balken(v)}  {v:4d} us ")


def roh(port, kanal, datei, stufe=""):
    import numpy as np

    port.reset_input_buffer()
    port.write(f"\nROH {kanal} {stufe}\n".encode())
    puffer = b""
    ende = time.time() + 6
    while time.time() < ende:
        puffer += port.read(max(1, port.in_waiting))
        m = re.search(rb"\nROH (\d+) (\d+) (\d)\n", puffer)
        if m:
            n = int(m[2]) * 4
            while len(puffer) - m.end() < n and time.time() < ende + 3:
                puffer += port.read(max(1, port.in_waiting))
            d = np.frombuffer(puffer[m.end() : m.end() + n // 4 * 4], np.uint32)
            np.save(datei, d)
            print(f"{len(d)} von {n // 4} Samples von Kanal {m[1].decode()}, Kennung {'gefunden' if m[3] == b'1' else 'nicht gefunden'} -> {datei}")
            return
    sys.exit("keine Antwort")


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    port = serial.Serial(None, 115200, timeout=0.5)
    port.port = sys.argv[1]
    port.dtr = port.rts = False  # sonst startet der C3 beim Öffnen neu
    with port:
        if len(sys.argv) == 2:
            try:
                live(port)
            except KeyboardInterrupt:
                return
        if sys.argv[2] == "ROH":
            return roh(port, int(sys.argv[3]), sys.argv[4], *sys.argv[5:6])
        port.write(("\n" + sys.argv[2] + "\n").encode())
        ende = time.time() + (30 if sys.argv[2] == "LERNEN" else 2)
        while time.time() < ende:
            z = port.readline().decode("ascii", "replace").strip()
            if z and not z.startswith("K "):
                print(z)


if __name__ == "__main__":
    main()
