"""Lässt firmware/src/link.c am PC gegen eine virtuelle Fernbedienung laufen: python sim_link.py"""
import ctypes as C
import subprocess
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from sim import HIER, FS, hamming, bits, crc16, paketbits, signal  # noqa: F401

QUELLEN = HIER.parent / "firmware" / "src"
DLL = HIER / "build" / "link.dll"
KANAELE = [1000 + 70 * i for i in range(14)]


class Zustand(C.Structure):
    _fields_ = [("channel", C.c_uint16 * 14), ("heard_us", C.c_int64), ("channels_us", C.c_int64), ("quality", C.c_uint8),
                ("locked", C.c_bool), ("packets", C.c_uint), ("listened", C.c_uint), ("skipped", C.c_uint), ("locks", C.c_uint),
                ("period_q8", C.c_int32), ("cfo_hz", C.c_int32), ("gain", C.c_int32), ("level", C.c_int32), ("fixed", C.c_int32),
                ("tune_us", C.c_uint), ("decode_us", C.c_uint), ("replies", C.c_uint), ("late", C.c_uint), ("asked", C.c_uint), ("confirmed", C.c_uint), ("scans", C.c_uint), ("syncs", C.c_uint), ("scan_us", C.c_uint)]


class Schluessel(C.Structure):
    _fields_ = [("id", C.c_uint8 * 4), ("hop", C.c_uint8 * 16)]


def bauen():
    DLL.parent.mkdir(exist_ok=True)
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-static", f"-I{HIER/'stub'}", f"-I{QUELLEN}", "-o", str(DLL),
                    str(QUELLEN / "link.c"), str(QUELLEN / "afhds2a.c"), str(HIER / "stub" / "stub.c"), "-lm"], check=True)


def entpacke(b):
    """38 Byte aus den Bits eines Pakets: Die ersten 4 von 7 Hamming-Bits sind die Daten."""
    daten = np.asarray(b[64:]).reshape(-1, 7)[:, :4].reshape(-1)
    return np.packbits(daten).tobytes()[:38]


class Sender:
    def __init__(self, lib, idn, start, periode=3855.375, ppm=20, cfo=40e3, an=((0, 1e12),), binden=False, tabelle=None, typ=0x58):
        self.id, self.start, self.p = bytes(idn), start, periode * (1 + ppm * 1e-6)
        self.cfo, self.an, self.binden, self.typ = cfo, an, binden, typ
        hop = (C.c_uint8 * 16)()
        lib.af_hop_table(self.id, hop)
        self.hop = list(tabelle or hop)
        self.antwort, self.gehoert, self.verpasst = {}, [], []

    def hoere(self, start, kanal, cfo, b):
        """Eine Antwort des C3: Kommt sie im Zuhörfenster auf dem richtigen Kanal an, und ist sie gültig?"""
        n = int((start - self.start) // self.p)
        t = start - (self.start + n * self.p)  # self.start: Beginn der Präambel
        d = entpacke(b)
        ok = 1250 + 100 <= t and t + 1250 <= self.p - 250 and kanal == self.hop[n % 16] and abs(cfo - self.cfo) < 15e3
        ok = ok and np.array_equal(paketbits(d), b) and d[1:9] == self.id + b"\x11\x22\x33\x44"
        (self.gehoert if ok else self.verpasst).append((t, d))
        if ok and d[0] == 0xAA and d[9] == 0xFC:
            self.antwort[n + 1] = 0xAA

    def pakete(self, von, bis):
        """(Startzeit, Kanal, Bits) aller Pakete, die in das Fenster ragen."""
        for n in range(int((von - self.start) // self.p) - 1, int((bis - self.start) // self.p) + 1):
            t = self.start + n * self.p
            if n < 0 or t + 1250 < von or t > bis or not any(a * 1e6 <= t < b * 1e6 for a, b in self.an):
                continue
            d = bytearray(b"\xff" * 38)
            d[1:5], d[5:9], d[37] = self.id, b"\x11\x22\x33\x44", 0
            if self.binden:
                d[0], d[9], d[10], d[11:27] = 0xBB, 1, 0, bytes(self.hop)
                yield t, (0x0D if n % 2 else 0x8C), paketbits(d)
                continue
            d[0] = self.antwort.get(n, 0x56 if n % 1569 == 0 else self.typ)
            if d[0] == 0x58:
                for c, v in enumerate(KANAELE):
                    d[9 + 2 * c], d[10 + 2 * c] = v & 255, v >> 8
            yield t, self.hop[n % 16], paketbits(d)


def welt(lib, sender, dauer, saat, tune=600, arbeit=1500, ebn0=15.0, stoerung=0.0, bei_schritt=None, pegel=None):
    """ebn0 gilt für den vollen Pegel; pegel(t_us): Dämpfung in dB.
    Verbindet Uhr und Funkteil der Attrappe mit den Sendern. Gibt step() für link.c zurück."""
    rng = np.random.default_rng(saat)
    iq = np.ctypeslib.as_array((C.c_uint32 * 32768).in_dll(lib, "radio_iq"))
    n0 = FS / 500e3 / 10 ** (ebn0 / 10)
    rauschen76 = 45.0  # am C3 gemessen: Rauschen bei Stufe 76
    stufe = C.c_uint.in_dll(lib, "stub_gain")
    schwelle = np.sqrt(n0)
    laenge = 1 << 18
    lager = np.sqrt(n0 / 2) * (rng.normal(size=laenge) + 1j * rng.normal(size=laenge))
    kanal = [0]

    def tune_cb(k):
        kanal[0] = k

    def capture_cb(start, n):
        ab = int(rng.integers(0, laenge - n))
        s = lager[ab : ab + n].copy()
        a_sig = 10 ** (-(pegel(start) if pegel else 0) / 20)
        for q in sender:
            for t, k, b in q.pakete(start, start + n / 16):
                if abs(k - kanal[0]) > 12:
                    continue
                neben = (k - kanal[0]) * 500e3
                s += a_sig * signal(b, (t - start) * 16, n, q.cfo + neben) * np.exp(2j * np.pi * 4e6 * np.arange(n) / FS + 1j * rng.uniform(0, 7))
        if rng.random() < stoerung:  # WLAN-Paket über alles
            a = int(rng.integers(0, n - 4000))
            s[a : a + 4000] += 6 * max(1, schwelle) * (rng.normal(size=4000) + 1j * rng.normal(size=4000))
        s = np.conj(s) * rauschen76 / schwelle * 10 ** ((stufe.value - 76) / 20) + (4 + 2j)  # Gleichanteil wie gemessen
        i = np.clip(np.round(s.real), -512, 511).astype(np.int64) & 0x3FF
        q = np.clip(np.round(s.imag), -512, 511).astype(np.int64) & 0x3FF
        iq[:n] = i | q << 10 | stufe.value << 20

    T, K, S = C.CFUNCTYPE(None, C.c_uint), C.CFUNCTYPE(None, C.c_int64, C.c_uint), C.CFUNCTYPE(C.c_bool)

    def step():
        t = lib.esp_timer_get_time()
        if bei_schritt:
            bei_schritt(t)
        return t < dauer * 1e6

    def send_cb(start, cfo, zeiger, zahl):
        b = np.unpackbits(np.ctypeslib.as_array(zeiger, (zahl // 8,)))
        sender[0].hoere(start, kanal[0], cfo, b)

    X = C.CFUNCTYPE(None, C.c_int64, C.c_int32, C.POINTER(C.c_uint8), C.c_uint)
    halten = (T(tune_cb), K(capture_cb), S(step), X(send_cb))
    C.c_void_p.in_dll(lib, "send_cb").value = C.cast(halten[3], C.c_void_p).value
    lib.stub_setup(halten[0], halten[1], tune, arbeit)
    return halten


def lade():
    lib = C.CDLL(str(DLL))
    lib.af_init()
    lib.esp_timer_get_time.restype = C.c_int64
    lib.link_learn.restype = C.c_bool
    lib.link_alive.restype = C.c_bool
    return lib, Zustand.in_dll(lib, "link_state")


ID = bytes.fromhex("5a3c7be2")


def schluessel(lib, idn):
    k = Schluessel()
    k.id[:] = list(idn)
    lib.af_hop_table(k.id, k.hop)
    return k


def folgen(name, kw_sender=None, kw_welt=None, dauer=6.0, fremd=False, aus=None, antworten=0):
    lib, z = lade()
    s = [Sender(lib, ID, 1012345.6, **(kw_sender or {}))]
    if fremd:
        s.append(Sender(lib, bytes.fromhex("01020304"), 1002222.2, cfo=-30e3))
        s.append(Sender(lib, ID, 1012345.6 + 1900, typ=0xAA, cfo=10e3))  # Telemetrie eines echten Empfängers
    lebt = []
    schritte = lambda t: lebt.append((t, bool(lib.link_alive()))) if not lebt or t - lebt[-1][0] > 2000 else None
    if aus:
        s[0].an = ((0, aus[0]), (aus[1], 1e6))
    k = schluessel(lib, ID)
    lib.link_sensor(0, 0, 1234)
    h = welt(lib, s, dauer, 5, bei_schritt=schritte, **(kw_welt or {}))
    lib.link_run(C.byref(k), h[2])
    erst = next((t for t, a in lebt if a), None)
    text = f"{name:44s} Verbindung nach {(erst or 0)/1e3-1000:5.0f} ms, {z.packets}/{z.listened} Pakete, {z.skipped} uebersprungen, {z.locks}x gefunden, Periode {z.period_q8/256:.2f} us, Stufe {z.gain} Pegel {z.level}, Qualitaet {z.quality} %"
    assert erst, text
    assert list(z.channel) == KANAELE, text
    g, v = s[0].gehoert, s[0].verpasst
    text += f", Antworten {len(g)}/{z.replies}, zu spaet {z.late}, Rueckfragen {z.confirmed}/{z.asked}"
    assert not v, text + f", nicht angekommen: {v[0]}"
    assert len(g) >= antworten, text
    if antworten:
        d = next(d for _, d in g if d[9] != 0xFC)
        assert d[0] == 0xAA and d[9] == 0xFE and d[13] == 0xFC and d[17:22] == bytes([0, 0, 0xD2, 4, 255]) and z.confirmed >= 0.9 * z.asked - 1, text + f" {d.hex()}"
    if aus:
        tot = next(t for t, a in lebt if t > aus[0] * 1e6 and not a) / 1e3 - aus[0] * 1e3
        neu = next(t for t, a in lebt if t > aus[1] * 1e6 and a) / 1e3 - aus[1] * 1e3
        text += f", Ausfall erkannt nach {tot:.0f} ms, zurueck nach {neu:.0f} ms"
        assert tot < 300 and neu < 1500, text
    return text, z.packets / max(1, z.listened)


def einrasten(name, fremd=False, arbeit=1500, anzahl=60, grenze=1000, **kw):
    """Zeit bis zu gültigen Kanalwerten, für zufällige Startzeitpunkte."""
    zeiten = []
    for n in range(anzahl):
        lib, z = lade()
        start = 1000000 + np.random.default_rng(n).uniform(-61686, 0)
        s = [Sender(lib, ID, start)]
        if fremd:
            s.append(Sender(lib, ID, start + 1900, typ=0xAA, cfo=10e3))
        z.channels_us = 0
        h = welt(lib, s, 4.0, n, arbeit=arbeit, **kw)
        T = C.CFUNCTYPE(C.c_bool)
        zeit = lambda: lib.esp_timer_get_time() / 1e6 - 1
        fertig = T(lambda: not (z.packets and z.channels_us) and zeit() < 3)
        k = schluessel(lib, ID)
        lib.link_run(C.byref(k), fertig)
        assert z.channels_us, f"{name}: Start {n} ohne Verbindung"
        zeiten.append(zeit() * 1e3)
    text = f"{name:44s} {anzahl} Starts: Mitte {np.median(zeiten):.0f} ms, laengste {max(zeiten):.0f} ms"
    return text, float(max(zeiten) < grenze)


def lernen(name, kw_sender=None, fremd=False, dauer=60.0, saat=5, **kw):
    lib, z = lade()
    s = [Sender(lib, ID, 1012345.6, **(kw_sender or {}))]
    if fremd:
        s.append(Sender(lib, ID, 1012345.6 + 1900, typ=0xAA, cfo=10e3))
    h = welt(lib, s, dauer, saat, **kw)
    k, kanal = Schluessel(), C.c_uint()
    ok = lib.link_learn(C.byref(k), C.byref(kanal), h[2])
    t = lib.esp_timer_get_time() / 1e6 - 1
    text = f"{name:44s} {'gefunden' if ok else 'NICHT gefunden'} nach {t:.1f} s auf Kanal {kanal.value}"
    assert ok and bytes(k.id) == ID and list(k.hop) == s[0].hop, text
    return text, 1


def pendel(t):
    return 20 - 20 * np.cos(2 * np.pi * t / 2e6)


def main():
    bauen()
    fremde_tabelle = [3, 50, 90, 130, 10, 60, 100, 140, 20, 70, 110, 150, 30, 80, 120, 160]
    faelle = [
        (folgen, ("folgen, 15 dB",), dict(antworten=100), 0.97),
        (folgen, ("folgen, Rechenzeit wie gemessen",), dict(kw_welt=dict(tune=1000, arbeit=2400), antworten=100), 0.97),
        (folgen, ("folgen, direkt daneben, 78 dB",), dict(kw_welt=dict(ebn0=78.0)), 0.97),
        (folgen, ("folgen, mittlerer Abstand, 45 dB",), dict(kw_welt=dict(ebn0=45.0)), 0.97),
        (folgen, ("folgen, Pegel schwankt um 40 dB in 1 s",), dict(kw_welt=dict(ebn0=70.0, pegel=pendel)), 0.95),
        (folgen, ("folgen, FlySky-Periode 3850, -60 kHz",), dict(kw_sender=dict(periode=3850.0, ppm=-40, cfo=-60e3)), 0.97),
        (folgen, ("folgen, 9 dB",), dict(kw_welt=dict(ebn0=9.0)), 0.85),
        (folgen, ("folgen, 25 % durch WLAN gestoert",), dict(kw_welt=dict(stoerung=0.25)), 0.6),
        (folgen, ("folgen, langsame Rechnung 3000 us",), dict(kw_welt=dict(arbeit=3000)), 0.97),
        (folgen, ("folgen, sehr langsam 6000 us",), dict(kw_welt=dict(arbeit=6000)), 0.97),
        (folgen, ("folgen, fremder Sender + Telemetrie",), dict(fremd=True), 0.9),
        (folgen, ("Sender 2 s aus",), dict(aus=(3.0, 5.0), dauer=8.0), 0.0),
        (einrasten, ("einrasten",), {}, 1),
        (einrasten, ("einrasten, mit Telemetrie",), dict(fremd=True), 1),
        (einrasten, ("einrasten, langsame Rechnung 3000 us",), dict(arbeit=3000), 1),
        (einrasten, ("einrasten, sehr langsam 6000 us",), dict(arbeit=6000), 0),
        (einrasten, ("einrasten, direkt daneben, 78 dB",), dict(ebn0=78.0, grenze=1500), 1),
        (einrasten, ("einrasten, 50 dB",), dict(ebn0=50.0, grenze=1500), 1),
        (lernen, ("anlernen direkt daneben, 78 dB",), dict(ebn0=78.0), 0),
        (lernen, ("anlernen im Betrieb",), {}, 0),
        (lernen, ("anlernen im Betrieb, mit Telemetrie",), dict(fremd=True, saat=6), 0),
        (lernen, ("anlernen im Bindemodus, eigene Tabelle",), dict(kw_sender=dict(binden=True, tabelle=fremde_tabelle)), 0),
    ]
    schlecht = 0
    with ProcessPoolExecutor(8) as pool:
        for f, (fn, a, kw, soll) in [(pool.submit(x[0], *x[1], **x[2]), x) for x in faelle]:
            try:
                text, anteil = f.result()
                gut = anteil >= soll
                print("ok     " if gut else "FEHLER ", text)
                schlecht += not gut
            except AssertionError as e:
                print("FEHLER ", e)
                schlecht += 1
    print("alles ok" if not schlecht else f"{schlecht} Fehler")
    raise SystemExit(bool(schlecht))


if __name__ == "__main__":
    main()
