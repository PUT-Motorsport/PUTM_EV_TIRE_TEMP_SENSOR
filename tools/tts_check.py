#!/usr/bin/env python3
"""
Tire Temp Sensor v3.0 - narzedzie testowe po UART (VCP ST-Link, 115200 8N1).

  python3 tools/tts_check.py                 # pelny test automatyczny
  python3 tools/tts_check.py check --warm    # + test reakcji na cieplo (dlon)
  python3 tools/tts_check.py check --can     # plytka w aucie: wymagaj ACK na CAN
  python3 tools/tts_check.py monitor         # podglad 4x16 na zywo w terminalu
  python3 tools/tts_check.py dump -o ee.bin  # zapis EEPROM czujnika do pliku
  python3 tools/tts_check.py wdg             # test watchdoga: plytka ma sie sama zresetowac

Test "math" przelicza Ta i To ze zrzutu EEPROM + surowej klatki niezaleznie
od firmware (wzory z datasheetu MLX90621, double) i porownuje z plytka.
Wymaga: pyserial (pip install pyserial). Zamknij PuTTY przed uruchomieniem.
"""
import argparse
import math
import re
import statistics
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("Brak pyserial: pip install pyserial")

DEFAULT_PORT = "/dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_001800353438510634313939-if02"
WHEEL_IDS = {"FL": 0x028, "FR": 0x029, "RL": 0x02A, "RR": 0x02B}   # PUTM_CAN_M.dbc, TireTemp_*
PERIOD_MS = 1000
ROWS, COLS = 4, 16

GREEN, RED, YEL, DIM, RST = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m"


# --------------------------------------------------------------------------
# UART
# --------------------------------------------------------------------------
class Board:
    def __init__(self, port, baud=115200):
        self.s = serial.Serial(port, baud, timeout=0.1)
        self.buf = b""   # niedokonczona linia - zachowana miedzy komendami
        time.sleep(0.1)

    def drain(self, t=0.3):
        end = time.time() + t
        while time.time() < end:
            self.s.read(4096)
        self.buf = b""

    def send(self, c):
        self.s.write(c.encode())

    def lines(self, timeout):
        """Generator linii do czasu timeout (s)."""
        end = time.time() + timeout
        while time.time() < end:
            self.buf += self.s.read(512)
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                yield line.decode(errors="replace").strip()

    def cmd_until(self, c, stop, timeout=5.0):
        """Wysyla komende i zbiera linie az ktoras zacznie sie od `stop`."""
        self.send(c)
        out = []
        for ln in self.lines(timeout):
            out.append(ln)
            if ln.startswith(stop):
                return out
        raise TimeoutError(f"brak '{stop}' po komendzie '{c}' (dostalem {len(out)} linii)")


# --------------------------------------------------------------------------
# Niezalezna implementacja wzorow MLX90621 (datasheet, double)
# --------------------------------------------------------------------------
def s8(v):
    return v - 256 if v > 127 else v


def s16(ee, lo):
    v = ee[lo] | (ee[lo + 1] << 8)
    return v - 65536 if v > 32767 else v


def u16(ee, lo):
    return ee[lo] | (ee[lo + 1] << 8)


def ref_calc(ee, raw, cfg):
    res = (cfg >> 4) & 3
    rs = 2.0 ** (3 - res)

    vth25 = s16(ee, 0xDA) / rs
    kt1 = s16(ee, 0xDC) / (2 ** (ee[0xD2] >> 4) * rs)
    kt2 = s16(ee, 0xDE) / (2 ** ((ee[0xD2] & 0x0F) + 10) * rs)
    ptat = raw[64]
    ta = (-kt1 + math.sqrt(kt1 ** 2 - 4 * kt2 * (vth25 - ptat))) / (2 * kt2) + 25

    a_com = s16(ee, 0xD0)
    da_scale = ee[0xD9] >> 4
    bi_scale = ee[0xD9] & 0x0F
    a_cp = s16(ee, 0xD3) / rs
    b_cp = s8(ee[0xD5]) / (2 ** bi_scale * rs)
    alpha_cp = u16(ee, 0xD6) / (2 ** ee[0xE2] * rs)
    tgc = s8(ee[0xD8]) / 32.0
    alpha0 = u16(ee, 0xE0) / 2 ** ee[0xE2]
    eps = u16(ee, 0xE4) / 32768.0
    if not (0 < eps <= 1):
        eps = 1.0
    ks_ta = s16(ee, 0xE6) / 2 ** 20
    ks4 = s8(ee[0xC4]) / 2 ** ((ee[0xC0] & 0x0F) + 8)

    dta = ta - 25
    tak4 = (ta + 273.15) ** 4
    vcp = s16(bytes([raw[65] & 0xFF, raw[65] >> 8]), 0) - (a_cp + b_cp * dta)

    to = []
    for i in range(64):
        ai = (a_com + (ee[i] << da_scale)) / rs
        bi = s8(ee[0x40 + i]) / (2 ** bi_scale * rs)
        vir = (raw[i] - 65536 if raw[i] > 32767 else raw[i]) - (ai + bi * dta)
        vir = (vir - tgc * vcp) / eps
        alpha = (alpha0 + ee[0x80 + i] / 2 ** ee[0xE3]) / rs
        ac = (1 + ks_ta * dta) * (alpha - tgc * alpha_cp)
        sx = ks4 * (ac ** 3 * vir + ac ** 4 * tak4) ** 0.25
        to.append((vir / (ac * (1 - ks4 * 273.15) + sx) + tak4) ** 0.25 - 273.15)
    return ta, to


def ref_zones(to, reject=10.0):
    out = []
    for z in range(8):
        px = sorted(to[r + c * 4] for c in (2 * z, 2 * z + 1) for r in range(4) if not math.isnan(to[r + c * 4]))
        if not px:
            out.append(float("nan"))
            continue
        med = statistics.median(px)
        out.append(statistics.median([p for p in px if p >= med - reject]))
    return out


def can_byte(t):
    if math.isnan(t):
        return 255
    if t <= 0:
        return 0
    if t >= 254:
        return 254
    return int(t + 0.5)


# --------------------------------------------------------------------------
# Parsowanie
# --------------------------------------------------------------------------
def parse_fixed(line):
    return [float("nan") if v == "nan" else int(v) / 100.0 for v in line.split(",")[1:]]


def get_export(b):
    lines = b.cmd_until("x", "X_END", timeout=5)
    d = {}
    for ln in lines:
        tag = ln.split(",", 1)[0]
        d[tag] = ln
    ee = bytes.fromhex(d["EE"].split(",", 1)[1])
    raw = [int(v, 16) for v in d["RAW"].split(",")[1:]]
    cfg = int(d["CFG"].split(",")[1], 16)
    return {
        "ee": ee, "raw": raw, "cfg": cfg,
        "stat": d["STAT"].split(",")[1:],
        "ta": parse_fixed(d["TA"])[0],
        "to": parse_fixed(d["TO"]),
        "zones": parse_fixed(d["ZONES"]),
        "canb": [int(v) for v in d["CANB"].split(",")[1:]],
    }


def parse_heartbeat(ln):
    # #12 t=13456 sens=OK Ta=26.8 bad=0 zones=a,b,... CAN=ok(ok 3 fail 0) cyc=40ms
    f = dict(p.split("=", 1) for p in ln.split()[1:] if "=" in p)
    zones = [float("nan") if z in ("nan", "+inf", "-inf") else float(z) for z in f["zones"].split(",")]
    return {"t": int(f["t"]), "sens": f["sens"], "ta": float(f["Ta"]) if f["Ta"] != "nan" else float("nan"),
            "zones": zones, "can_ok": f["CAN"].startswith("ok"), "cyc": int(f["cyc"].rstrip("ms"))}


# --------------------------------------------------------------------------
# Test
# --------------------------------------------------------------------------
class Report:
    def __init__(self):
        self.rows = []

    def add(self, ok, name, detail="", warn=False):
        tag = f"{YEL}WARN{RST}" if (warn and not ok) else (f"{GREEN}PASS{RST}" if ok else f"{RED}FAIL{RST}")
        print(f"  [{tag}] {name}" + (f"  {DIM}{detail}{RST}" if detail else ""))
        self.rows.append((ok or warn, name))

    @property
    def failed(self):
        return [n for ok, n in self.rows if not ok]


def run_check(b, args):
    r = Report()
    b.send("q")          # cisza w heartbeat na czas testu
    b.send("w")
    b.drain(0.5)

    print("\n== Komunikacja ==")
    try:
        out = b.cmd_until("p", "pong", timeout=3)
        r.add(True, "UART TX+RX (ping/pong)", out[-1])
    except TimeoutError as e:
        r.add(False, "UART TX+RX (ping/pong)", str(e))
        return r

    info = b.cmd_until("i", "Komendy", timeout=3)
    for ln in info:
        if ln.startswith(("MCU", "Clocks", "Reset", "UID", "Kolo", "build")):
            print(f"    {DIM}{ln}{RST}")
    r.add(any("DEVID 0x467" in ln for ln in info), "MCU = STM32G0B1/C1 (DEVID 0x467)")

    print("\n== I2C ==")
    scan = b.cmd_until("s", "->", timeout=5)
    # only the "I2C2 scan:" line lists devices; the "->" line always names 0x50/0x60 as expected
    found = " ".join(ln for ln in scan if ln.startswith("I2C2 scan:")).split()
    r.add("0x50" in found, "MLX90621 EEPROM odpowiada na 0x50")
    r.add("0x60" in found, "MLX90621 RAM odpowiada na 0x60")

    print("\n== Self-test na plytce ==")
    st = b.cmd_until("t", "SELFTEST:", timeout=8)
    for ln in st:
        if ln.startswith("[FAIL]"):
            print(f"    {RED}{ln}{RST}")
        elif not ln.startswith(("[ OK ]", "---", "SELFTEST")):
            print(f"    {DIM}{ln}{RST}")
    r.add(st[-1].endswith("PASS"), "Self-test firmware", st[-1])

    print("\n== Stan plytki (komenda d) ==")
    txt = "\n".join(b.cmd_until("d", "=== KONIEC RAPORTU", timeout=5))
    m = re.search(r"VDD (\d+\.\d+) V", txt)
    vdd = float(m.group(1)) if m else float("nan")
    r.add(3.13 <= vdd <= 3.47, "VDD 3.3 V +-5%", f"{vdd:.2f} V")
    m = re.search(r"CAN    : ID (0x[0-9A-Fa-f]+)(?: \((\w+)\))?", txt)
    if args.wheel:
        want_id = WHEEL_IDS[args.wheel]
        got_id = int(m.group(1), 16) if m else None
        got_wheel = m.group(2) if m else None
        r.add(got_id == want_id and got_wheel in (None, args.wheel),
              f"Kolo {args.wheel}: ramka CAN na ID 0x{want_id:03X}",
              f"plytka: ID {m.group(1) if m else '?'} ({got_wheel or 'brak nazwy kola'})")
    elif m:
        print(f"    {DIM}CAN ID {m.group(1)} ({m.group(2) or '?'}); --wheel XX = sprawdz kolo{RST}")
    m = re.search(r"temp\. MCU (-?\d+\.\d+)", txt)
    tmcu = float(m.group(1)) if m else float("nan")
    r.add(-20 < tmcu < 85, "Temperatura MCU sensowna", f"{tmcu:.1f} C")
    r.add("flaga POR OK" in txt, "MLX bez brown-outu (flaga POR)")
    m = re.search(r"tryb ([\w-]+)", txt)
    mode = m.group(1) if m else "NORMAL"   # starszy firmware nie podaje trybu
    loopback = mode.endswith("LOOPBACK")
    m = re.search(r"stan ([\w-]+).*?TEC (\d+), REC (\d+), ostatni blad ([\w ]+?),", txt)
    if m:
        state, tec, rec, lec = m.group(1), int(m.group(2)), int(m.group(3)), m.group(4)
        hint = "" if args.can else " (bez drugiego wezla to normalne; --can = wymagaj)"
        r.add(state == "ERROR-ACTIVE", "CAN w stanie ERROR-ACTIVE", f"{state}, TEC {tec} REC {rec}{hint}",
              warn=not args.can)
        if loopback:
            # Kontroler ignoruje brak ACK i odbiera wlasne ramki, wiec TEC/ACK nic nie mowia o magistrali.
            m = re.search(r"potwierdzone (\d+), odebrane (\d+)", txt)
            sent, got = (int(m.group(1)), int(m.group(2))) if m else (0, 0)
            # ostatnia ramka moze byc jeszcze w drodze
            r.add(sent > 0 and abs(sent - got) <= 1, f"CAN {mode}: kontroler odbiera wlasne ramki",
                  f"wyslane {sent}, odebrane {got}")
            r.add(False, "CAN: ACK od innego wezla", f"w trybie {mode} nie da sie tego sprawdzic",
                  warn=not args.can)
        else:
            r.add(tec == 0 and lec != "ACK", "CAN: ramki potwierdzane (ACK) przez inny wezel",
                  f"TEC {tec}, ostatni blad: {lec}{hint}", warn=not args.can)
    else:
        r.add(False, "Raport CAN w komendzie d", "nie znalazlem linii stanu")

    print("\n== Poprawnosc obliczen (firmware vs niezalezny wzor) ==")
    time.sleep(1.2)  # nowa klatka po self-tescie
    for _ in range(3):  # a frame from a cycle where the sensor failed cannot be checked
        x = get_export(b)
        if x["stat"][0] == "OK":
            break
        time.sleep(1.0)
    print(f"    {DIM}status={x['stat']} cfg=0x{x['cfg']:04X} PTAT={x['raw'][64]} CP={x['raw'][65]}{RST}")
    valid = []
    if x["stat"][0] != "OK":
        r.add(False, "Obliczenia: klatka z poprawnym odczytem czujnika", f"status czujnika {x['stat'][0]} w 3 probach")
    else:
        ta_ref, to_ref = ref_calc(x["ee"], x["raw"], x["cfg"])
        dta = abs(ta_ref - x["ta"])
        r.add(dta < 0.02, "Ta zgodne z wzorem", f"plytka {x['ta']:.2f} C, PC {ta_ref:.3f} C, diff {dta:.3f}")
        diffs = [abs(a - b2) for a, b2 in zip(to_ref, x["to"]) if not math.isnan(b2)]
        mx = max(diffs) if diffs else float("inf")
        r.add(len(diffs) == 64 and mx < 0.05, "To 64 pikseli zgodne z wzorem", f"max diff {mx:.3f} C, waznych {len(diffs)}/64")
        zref = ref_zones(x["to"])
        zd = max(abs(a - b2) for a, b2 in zip(zref, x["zones"]))
        r.add(zd < 0.02, "Strefy (mediana + filtr zimnych pikseli) zgodne", f"max diff {zd:.3f} C")
        # strefy przychodza z dokladnoscia 0.01 C, wiec wartosc wypisana jako x.50
        # mogla byc w firmware x.497 albo x.503 - wtedy dopuszczamy oba bajty
        can_ok = all(c == can_byte(z) or (not math.isnan(z) and c in (can_byte(z - 0.005), can_byte(z + 0.005)))
                     for z, c in zip(x["zones"], x["canb"]))
        r.add(can_ok, "Bajty CAN = zaokraglone strefy", f"{x['canb']}")
        r.add(-20 < x["ta"] < 85, "Ta (temp. czujnika) sensowna", f"{x['ta']:.1f} C")
        valid = [t for t in x["to"] if not math.isnan(t)]
        if valid:
            r.add(max(valid) - min(valid) < 30, "Rozrzut pikseli < 30 C (scena przy biurku)",
                  f"min {min(valid):.1f} max {max(valid):.1f}", warn=True)

    print(f"\n== Stabilnosc ({args.samples} cykli) ==")
    b.send("n")
    hb = []
    for ln in b.lines(args.samples * PERIOD_MS / 1000 + 3):
        if ln.startswith("#"):
            try:
                hb.append(parse_heartbeat(ln))
            except (KeyError, ValueError):
                pass
            if len(hb) >= args.samples:
                break
    b.send("q")
    if len(hb) < 3:
        r.add(False, "Heartbeat", f"odebrano tylko {len(hb)} linii")
        return r
    dts = [b2["t"] - a["t"] for a, b2 in zip(hb, hb[1:])]
    r.add(all(abs(d - PERIOD_MS) <= 20 for d in dts), f"Okres petli {PERIOD_MS} ms +-20", f"{dts}")
    r.add(all(h["sens"] == "OK" for h in hb), "Czujnik OK w kazdym cyklu")
    r.add(max(h["cyc"] for h in hb) < PERIOD_MS // 2, "Czas obliczen < 50% okresu", f"max {max(h['cyc'] for h in hb)} ms")
    # Zones are NaN in cycles where the sensor failed; that is already a FAIL above.
    per_zone = [[h["zones"][z] for h in hb if not math.isnan(h["zones"][z])] for z in range(8)]
    if all(len(v) >= 2 for v in per_zone):
        noise = max(statistics.pstdev(v) for v in per_zone)
        r.add(noise < 0.5, "Szum stref (odch. std.) < 0.5 C przy statycznej scenie", f"max {noise:.2f} C", warn=True)
    else:
        r.add(False, "Szum stref (odch. std.) < 0.5 C przy statycznej scenie", "za malo poprawnych cykli", warn=True)
    r.add(all(h["can_ok"] for h in hb), "CAN Send() przyjmuje ramki do kolejki",
          "bez ACK retransmisja zapelnia TX FIFO - patrz ACK wyzej", warn=not args.can)

    if args.warm and valid:
        print("\n== Reakcja na cieplo ==")
        base = max(valid)
        input(f"    Przyloz dlon ~5 cm przed czujnik i nacisnij Enter (teraz max {base:.1f} C)...")
        b.send("n")
        peak = base
        for ln in b.lines(6):
            if ln.startswith("#"):
                h = parse_heartbeat(ln)
                peak = max([peak] + [z for z in h["zones"] if not math.isnan(z)])
        b.send("q")
        r.add(peak - base > 3, "Czujnik widzi cieplo dloni (+3 C)", f"{base:.1f} -> {peak:.1f} C")

    b.send("n")
    return r


def run_wdg(b):
    """Komenda '!' zawiesza plytke bez odswiezania IWDG; oczekiwany reset po ~4 s."""
    r = Report()
    b.send("q")
    b.drain(0.5)
    print("\n== Watchdog (IWDG) ==")
    try:
        b.cmd_until("!", "WDG test:", timeout=3)
    except TimeoutError as e:
        r.add(False, "Plytka przyjela komende '!'", str(e))
        return r
    t0 = time.time()
    last_ms = 0
    reset_line = warn_line = None
    t_reset = None
    for ln in b.lines(12):
        m = re.match(r"WDG test: (\d+) ms", ln)
        if m:
            last_ms = int(m.group(1))
        elif "PUTM EV TIRE TEMP SENSOR" in ln and t_reset is None:
            t_reset = time.time() - t0
        elif ln.startswith("Reset") and reset_line is None:
            reset_line = ln
        elif "reset wykonal watchdog" in ln:
            warn_line = ln
        elif ln.startswith("--- start petli"):
            break
    r.add(t_reset is not None, "Plytka zresetowala sie sama",
          f"po ~{t_reset:.1f} s, ostatnie 'WDG test' {last_ms} ms" if t_reset else "brak bannera w 12 s")
    if t_reset is not None:
        r.add(3.0 <= t_reset <= 5.5, "Czas do resetu ~4 s (3.8..4.3 s +- opoznienie UART)", f"{t_reset:.1f} s")
    r.add(reset_line is not None and "IWDG" in reset_line, "Przyczyna resetu = IWDG", reset_line or "brak linii Reset")
    r.add(warn_line is not None, "Ostrzezenie po resecie przez watchdog", warn_line or "brak")
    b.send("n")
    return r


# --------------------------------------------------------------------------
# Monitor
# --------------------------------------------------------------------------
def color(t, lo, hi):
    if math.isnan(t):
        return "\033[48;5;240m  nan "
    x = 0 if hi <= lo else (t - lo) / (hi - lo)
    palette = [17, 18, 19, 25, 31, 37, 43, 49, 154, 190, 226, 220, 214, 208, 202, 196]
    c = palette[min(len(palette) - 1, max(0, int(x * len(palette))))]
    fg = 30 if c >= 154 else 97
    return f"\033[48;5;{c}m\033[{fg}m{t:6.1f}"


def run_monitor(b):
    b.send("q")
    b.send("v")
    ta, zones = float("nan"), []
    print("\033[2J", end="")
    try:
        for ln in b.lines(1e9):
            if ln.startswith("TA,"):
                ta = parse_fixed(ln)[0]
            elif ln.startswith("ZONES,"):
                zones = parse_fixed(ln)
            elif ln.startswith("TO,"):
                to = parse_fixed(ln)
                v = [t for t in to if not math.isnan(t)]
                lo, hi = (min(v), max(v)) if v else (0, 1)
                out = ["\033[H", f"Tire Temp Sensor  Ta={ta:.1f} C  min={lo:.1f}  max={hi:.1f}   (Ctrl+C = koniec)\n\n"]
                for r in range(ROWS):
                    out.append("".join(color(to[r + c * 4], lo, hi) for c in range(COLS)) + RST + "\n")
                out.append("\nStrefy -> CAN:\n")
                out.append("".join(f"{color(z, lo, hi)}      " for z in zones) + RST + "\n")
                print("".join(out), end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        b.send("w")
        b.send("n")
        print(RST)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default=DEFAULT_PORT, help="port szeregowy (domyslnie VCP ST-Link)")
    sub = ap.add_subparsers(dest="cmd")
    c = sub.add_parser("check", help="pelny test (domyslnie)")
    c.add_argument("--samples", type=int, default=6, help="liczba cykli testu stabilnosci")
    c.add_argument("--warm", action="store_true", help="test reakcji na cieplo dloni")
    c.add_argument("--can", action="store_true", help="magistrala CAN podlaczona - wymagaj ACK od innego wezla")
    c.add_argument("--wheel", choices=sorted(WHEEL_IDS), help="sprawdz, czy plytka nadaje jako to kolo (ID CAN)")
    sub.add_parser("monitor", help="podglad 4x16 na zywo")
    d = sub.add_parser("dump", help="zapis EEPROM czujnika")
    d.add_argument("-o", "--out", default="mlx90621_eeprom.bin")
    sub.add_parser("wdg", help="test watchdoga (plytka sie zresetuje)")
    args = ap.parse_args()
    if args.cmd is None:
        args = ap.parse_args(["-p", args.port, "check"])

    try:
        b = Board(args.port)
    except serial.SerialException as e:
        sys.exit(f"Nie moge otworzyc {args.port}: {e}\n(zamknij PuTTY / inny terminal)")

    if args.cmd == "monitor":
        run_monitor(b)
    elif args.cmd == "dump":
        b.send("q")
        b.drain()
        x = get_export(b)
        open(args.out, "wb").write(x["ee"])
        b.send("n")
        print(f"EEPROM zapisany do {args.out} (cfg=0x{x['cfg']:04X})")
    else:
        rep = run_wdg(b) if args.cmd == "wdg" else run_check(b, args)
        print()
        if rep.failed:
            print(f"{RED}WYNIK: FAIL{RST} - {len(rep.failed)} z {len(rep.rows)}: " + "; ".join(rep.failed))
            sys.exit(1)
        print(f"{GREEN}WYNIK: PASS{RST} - {len(rep.rows)} testow")


if __name__ == "__main__":
    main()
