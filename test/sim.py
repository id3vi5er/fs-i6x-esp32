"""Prüft firmware/src/afhds2a.c am PC mit künstlichen Funksignalen.

Der Sender hier ist unabhängig vom C-Code geschrieben (Hamming aus der Generatormatrix, CRC als
Polynomdivision). Aufruf: python sim.py [schnell|voll]
"""
import ctypes as C
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HIER = Path(__file__).resolve().parent
QUELLE = HIER.parent / "firmware" / "src" / "afhds2a.c"
DLL = HIER / "build" / "afhds2a.dll"
FS = 16e6
SYNC = bytes.fromhex("5475C52A")


class Sync(C.Structure):
    _fields_ = [("at", C.c_int32), ("cfo", C.c_int32), ("quality", C.c_int32), ("inverted", C.c_bool)]


class Paket(C.Structure):
    _fields_ = [("data", C.c_uint8 * 38), ("fixed", C.c_uint8), ("level", C.c_int32)]


def bauen():
    DLL.parent.mkdir(exist_ok=True)
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-static", "-o", str(DLL), str(QUELLE), "-lm"], check=True)


def lade():
    lib = C.CDLL(str(DLL))
    lib.af_init()
    lib.af_frontend.restype = C.c_uint32
    lib.af_sync.restype = C.c_bool
    lib.af_decode.restype = C.c_bool
    lib.af_crc.restype = C.c_uint16
    return lib


# ---------------------------------------------------------------- Sender
def crc16(daten):
    r = 0x1D0F
    for byte in daten:
        for i in range(7, -1, -1):
            oben = (r >> 15) ^ (byte >> i & 1)
            r = (r << 1) & 0xFFFF
            if oben:
                r ^= 0x1021
    return r


def bits(daten):
    return np.unpackbits(np.frombuffer(bytes(daten), np.uint8))


def hamming(b):
    d = b.reshape(-1, 4)
    a, b_, c, e = d.T
    return np.stack([a, b_, c, e, a ^ b_ ^ c, b_ ^ c ^ e, a ^ b_ ^ e], 1).reshape(-1)


def paketbits(daten, praeambel=4):
    crc = crc16(daten)
    return np.concatenate([bits(b"\xaa" * praeambel), bits(SYNC), hamming(bits(bytes(daten) + crc.to_bytes(2, "big")))])


def signal(b, start, n, cfo, hub=186e3, takt_ppm=0.0, bt=None):
    """Komplexes Basisband bei FS, Paketanfang bei Sample start (auch gebrochen)."""
    t = (np.arange(n) - start) / FS
    k = np.floor(t * 500e3 * (1 + takt_ppm * 1e-6)).astype(int)
    drin = (k >= 0) & (k < len(b))
    f = np.where(drin, np.where(b[np.clip(k, 0, len(b) - 1)] > 0, hub, -hub), 0.0)
    if bt:
        s = np.sqrt(np.log(2)) / (2 * np.pi * bt * 500e3) * FS
        x = np.arange(-int(4 * s), int(4 * s) + 1)
        g = np.exp(-x * x / (2 * s * s))
        f = np.convolve(f, g / g.sum(), "same")
    return drin * np.exp(1j * (2 * np.pi * np.cumsum(f) / FS + 2 * np.pi * cfo * t))


def aufnahme(rng, b, start, n, ebn0_db, cfo, amplitude=60.0, **kw):
    """So, wie der C3 es ablegt: Kanal bei +4 MHz, Spektrum gespiegelt, 10 Bit, mit Gleichanteil."""
    s = signal(b, start, n, cfo, **kw) * np.exp(1j * (2 * np.pi * 4e6 * np.arange(n) / FS + rng.uniform(0, 7)))
    n0 = FS / 500e3 / 10 ** (ebn0_db / 10)  # Rauschleistung je Sample bei Signalleistung 1
    s = s + np.sqrt(n0 / 2) * (rng.normal(size=n) + 1j * rng.normal(size=n))
    skala = min(amplitude, 150 / np.sqrt(1 + n0))
    s = np.conj(s) * skala + (7 - 4j)
    i = np.clip(np.round(s.real), -512, 511).astype(np.int64) & 0x3FF
    q = np.clip(np.round(s.imag), -512, 511).astype(np.int64) & 0x3FF
    return (i | q << 10 | 40 << 20).astype(np.uint32)


def empfange(lib, iq, von=0, bis=None, fehler=4):
    puffer = np.ascontiguousarray(iq).copy()
    zeiger = puffer.ctypes.data_as(C.c_void_p)
    n = lib.af_frontend(zeiger, len(puffer), zeiger)
    s, p = Sync(), Paket()
    if not lib.af_sync(zeiger, n, von, n if bis is None else bis, fehler, C.byref(s)):
        return None, None, False
    return s, p, lib.af_decode(zeiger, n, C.byref(s), C.byref(p))


# ---------------------------------------------------------------- Prüfungen
def zufallspaket(rng):
    d = bytearray(38)
    d[0] = 0x58
    d[1:9] = rng.integers(0, 256, 8, dtype=np.uint8).tobytes()
    for c in range(14):
        v = int(rng.integers(988, 2013))
        d[9 + 2 * c], d[10 + 2 * c] = v & 255, v >> 8
    return bytes(d)


def messpunkt(a):
    ebn0, cfo, menge, saat, kw = a
    lib, rng = lade(), np.random.default_rng(saat)
    sync = gut = falsch = 0
    ablage = []
    for _ in range(menge):
        d, start = zufallspaket(rng), rng.uniform(900, 1400)
        s, p, ok = empfange(lib, aufnahme(rng, paketbits(d), start, 23200, ebn0, cfo, **kw))
        sync += s is not None
        if ok:
            gut += bytes(p.data) == d
            falsch += bytes(p.data) != d
            ablage.append(s.cfo * 2e6 / 65536 - cfo)
    return a, sync, gut, falsch, (np.mean(ablage), np.std(ablage)) if ablage else (0, 0)


def rauschen(a):
    saat, menge = a
    lib, rng = lade(), np.random.default_rng(saat)
    leer = np.zeros(1, np.uint8)
    sync = ok = 0
    for _ in range(menge):
        s, _, g = empfange(lib, aufnahme(rng, leer, 10**7, 31984, 0, 0))
        sync += s is not None
        ok += g
    return sync, ok


def grundlagen(lib):
    tab = [0, 0x16, 0x2C, 0x3A, 0x4E, 0x58, 0x62, 0x74, 0x8A, 0x9C, 0xA6, 0xB0, 0xC4, 0xD2, 0xE8, 0xFE]  # TinyHawkFlyskyRx
    for d in range(16):
        w = hamming(np.array([d >> 3 & 1, d >> 2 & 1, d >> 1 & 1, d & 1], np.uint8))
        assert int("".join(map(str, w)), 2) << 1 == tab[d]
    d = bytes(range(38))
    assert lib.af_crc(d, 38) == crc16(d)
    # Sprungtabelle gegen eine Nachbildung des OpenI6X-Codes
    rng = np.random.default_rng(1)
    for _ in range(500):
        idn = rng.integers(0, 256, 4, dtype=np.uint8).tobytes()
        rnd, hop = int.from_bytes(idn, "little"), []
        while len(hop) < 16:
            k = len(hop)
            band = (((k << 1) | ((k >> 1) & 1)) + idn[3]) & 3
            rnd = (rnd * 0x0019660D + 0x3C6EF35F) & 0xFFFFFFFF
            ch = band * 41 + 1 + ((rnd >> k) % 41)
            if all(abs(ch - h) >= 5 for h in hop):
                hop.append(ch)
        aus = (C.c_uint8 * 16)()
        lib.af_hop_table(idn, aus)
        assert list(aus) == hop
    print("Grundlagen (Hamming, CRC, 500 Sprungtabellen): ok")


def main():
    voll = "voll" in sys.argv
    bauen()
    lib = lade()
    grundlagen(lib)
    menge = 400 if voll else 100
    punkte = [(e, 0, menge, 10 + e, {}) for e in (30, 14, 12, 11, 10, 9, 8, 7, 6)]
    punkte += [(12, c, menge, 50 + i, {}) for i, c in enumerate((-100e3, -60e3, 60e3, 100e3))]
    punkte += [(12, 30e3, menge, 60, dict(takt_ppm=40)), (12, 0, menge, 61, dict(bt=0.5)), (12, 0, menge, 62, dict(hub=160e3)),
               (12, 0, menge, 63, dict(hub=-186e3)), (30, 0, menge, 64, dict(amplitude=4.0))]
    with ProcessPoolExecutor() as pool:
        lauf = pool.map(messpunkt, punkte)
        leer = pool.map(rauschen, [(s, 40) for s in range(20)])
        print(f"{'Eb/N0':>6} {'Ablage':>8}  Kennung  Paket ok  falsch  Ablagefehler (kHz)  Besonderheit")
        schlecht = 0
        for (e, c, m, _, kw), sync, gut, falsch, (mw, sd) in lauf:
            print(f"{e:4d} dB {c/1e3:5.0f}kHz  {100*sync/m:6.1f}%  {100*gut/m:6.1f}%  {falsch:5d}   {mw/1e3:6.1f} +- {sd/1e3:4.1f}      {kw or ''}")
            schlecht += falsch
            if e >= 12:
                assert gut / m >= 0.97, "zu viele Pakete verloren"
        r = list(leer)
        print(f"nur Rauschen, {40*len(r)} Aufnahmen zu 2 ms: {sum(x[0] for x in r)} falsche Kennungen, {sum(x[1] for x in r)} falsche Pakete")
        assert not schlecht and not sum(x[1] for x in r)
    print("alles ok")


if __name__ == "__main__":
    main()
