#!/usr/bin/env python3
"""Wgrywanie firmware na kamery ESP32-S3 przez Wi-Fi (OTA).

Uruchamiaj z folderu projektu ESP-IDF (tam, gdzie jest katalog build/):

    python wgraj_ota.py                       # najnowszy build/*.bin na wszystkie kamery
    python wgraj_ota.py -k cam3 cam5          # tylko wybrane
    python wgraj_ota.py --info                # tylko pokaż, co jest wgrane na każdej
    python wgraj_ota.py sciezka/do/app.bin    # konkretny plik

Wymaga tylko Pythona (bez dodatkowych bibliotek).
"""
import argparse
import glob
import http.client
import json
import os
import struct
import sys
import time
import urllib.request

CAMS = {
    "cam0": "192.168.1.200",
    "cam1": "192.168.1.201",
    "cam2": "192.168.1.202",
    "cam3": "192.168.1.203",
    "cam4": "192.168.1.204",
    "cam5": "192.168.1.205",
    "test_cam": "192.168.1.206",
}
DEFAULT_SET = ["cam0", "cam1", "cam2", "cam3", "cam4", "cam5"]
TOKEN = "inzynierka-ota"          # musi się zgadzać z OTA_TOKEN w firmware
PORT = 80
SKIP_BINS = {"bootloader.bin", "partition-table.bin", "ota_data_initial.bin"}

if os.name == "nt":
    os.system("")                 # kolory ANSI w konsoli Windows
try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass
G, Y, R, B, X = "\033[32m", "\033[33m", "\033[31m", "\033[1m", "\033[0m"


# ------------------------------------------------------------------ plik .bin
def find_bin():
    cands = [p for p in glob.glob(os.path.join("build", "*.bin")) if os.path.basename(p) not in SKIP_BINS]
    if not cands:
        sys.exit(f"{R}Nie znalazłem build/*.bin – uruchom z folderu projektu albo podaj ścieżkę do pliku.{X}")
    return max(cands, key=os.path.getmtime)


def read_app_desc(data):
    """Czyta esp_app_desc_t z obrazu aplikacji (offset 32: nagłówek obrazu 24 B + segmentu 8 B)."""
    if len(data) < 32 + 256 or data[0] != 0xE9:
        raise ValueError("to nie jest plik aplikacji ESP (pierwszy bajt != 0xE9)")
    magic, = struct.unpack_from("<I", data, 32)
    if magic != 0xABCD5432:
        raise ValueError("brak opisu aplikacji (esp_app_desc_t) – czy to na pewno build/<projekt>.bin?")
    cstr = lambda off, n: data[32 + off:32 + off + n].split(b"\0")[0].decode(errors="replace")
    return {
        "version": cstr(16, 32), "project": cstr(48, 32), "time": cstr(80, 16),
        "date": cstr(96, 16), "idf": cstr(112, 32), "elf_sha": data[32 + 144:32 + 152].hex(),
    }


# ------------------------------------------------------------------ płytka
def get_info(host, timeout=3.0):
    try:
        with urllib.request.urlopen(f"http://{host}:{PORT}/ota/info", timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:
        return None


def upload(host, data, token):
    total = len(data)
    conn = http.client.HTTPConnection(host, PORT, timeout=60)
    conn.putrequest("POST", "/ota")
    conn.putheader("Content-Type", "application/octet-stream")
    conn.putheader("Content-Length", str(total))
    conn.putheader("X-OTA-Token", token)
    conn.endheaders()
    sent, step, t0 = 0, 16384, time.time()
    while sent < total:
        conn.send(data[sent:sent + step])
        sent = min(sent + step, total)
        pct = sent * 100 // total
        bar = "#" * (pct // 4)
        speed = sent / 1024 / max(time.time() - t0, 1e-3)
        print(f"\r   [{bar:<25}] {pct:3d}%  {sent // 1024}/{total // 1024} kB  {speed:5.0f} kB/s", end="", flush=True)
    print()
    resp = conn.getresponse()
    body = resp.read().decode(errors="replace").strip()
    conn.close()
    return resp.status, body


def wait_back(host, timeout=60):
    time.sleep(3)                       # płytka się restartuje
    t0 = time.time()
    while time.time() - t0 < timeout:
        info = get_info(host, timeout=2)
        if info:
            return info, time.time() - t0 + 3
        time.sleep(1)
    return None, timeout


def short(info):
    return f"{info.get('project', '?')} {info.get('version', '?')} ({info.get('date', '')} {info.get('time', '')}) " \
           f"[{info.get('partition', '?')}, {info.get('state', '?')}]"


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description="Wgrywanie firmware na kamery przez Wi-Fi (OTA)")
    ap.add_argument("bin", nargs="?", help="plik .bin aplikacji (domyślnie najnowszy z build/)")
    ap.add_argument("-k", "--kamery", nargs="+", default=DEFAULT_SET, help="np. cam0 cam3 (domyślnie cam0..cam5)")
    ap.add_argument("--token", default=TOKEN)
    ap.add_argument("--info", action="store_true", help="tylko pokaż wersje na płytkach")
    ap.add_argument("--wymus", action="store_true", help="wgraj nawet, jeśli płytka ma już tę samą wersję")
    args = ap.parse_args()

    for k in args.kamery:
        if k not in CAMS:
            sys.exit(f"{R}Nieznana kamera {k}. Dostępne: {', '.join(CAMS)}{X}")

    if args.info:
        for k in args.kamery:
            info = get_info(CAMS[k])
            print(f"{k:<9}{CAMS[k]:<16}" + (short(info) if info else
                  f"{R}brak odpowiedzi (offline albo firmware bez OTA){X}"))
        return

    path = args.bin or find_bin()
    data = open(path, "rb").read()
    try:
        desc = read_app_desc(data)
    except ValueError as e:
        sys.exit(f"{R}{path}: {e}{X}")
    print(f"{B}Plik:{X} {path}  ({len(data) / 1024:.0f} kB)")
    print(f"{B}Firmware:{X} {desc['project']} {desc['version']}  skompilowany {desc['date']} {desc['time']}  "
          f"IDF {desc['idf']}  sha {desc['elf_sha']}")
    print(f"{B}Kamery:{X} {' '.join(args.kamery)}\n")

    results = []
    for k in args.kamery:
        host = CAMS[k]
        print(f"{B}{k}{X} ({host})")
        before = get_info(host)
        if not before:
            print(f"   {R}brak odpowiedzi na /ota/info – offline albo na płytce jest firmware bez OTA (wgraj raz przez USB){X}\n")
            results.append((k, "offline / bez OTA", R)); continue
        print(f"   teraz: {short(before)}")
        if before.get("elf_sha") == desc["elf_sha"] and not args.wymus:
            print(f"   {G}ma już tę wersję – pomijam (--wymus, żeby wgrać mimo to){X}\n")
            results.append((k, "bez zmian (ta sama wersja)", G)); continue
        if before.get("next_partition") in (None, "brak"):
            print(f"   {R}płytka nie ma partycji OTA – wgraj raz przez USB wersję z partitions.csv{X}\n")
            results.append((k, "brak partycji OTA", R)); continue
        if before.get("next_size") and len(data) > before["next_size"]:
            print(f"   {R}plik za duży dla partycji ({len(data)} > {before['next_size']} B){X}\n")
            results.append((k, "plik za duży", R)); continue
        if before.get("project") and before["project"] != desc["project"]:
            print(f"   {Y}uwaga: zmiana projektu {before['project']} -> {desc['project']}{X}")

        try:
            status, body = upload(host, data, args.token)
        except Exception as e:
            print(f"   {R}błąd wysyłania: {e}{X}\n")
            results.append((k, f"błąd wysyłania ({type(e).__name__})", R)); continue
        if status != 200:
            print(f"   {R}płytka odrzuciła: HTTP {status} {body}{X}\n")
            results.append((k, f"odrzucone: {body}", R)); continue
        print(f"   płytka: {body}")

        after, dt = wait_back(host)
        if not after:
            print(f"   {R}nie wróciła do sieci w 60 s – sprawdź log przez USB{X}\n")
            results.append((k, "nie wróciła po restarcie", R)); continue
        if after.get("elf_sha") != desc["elf_sha"]:
            print(f"   {R}wróciła ze STARĄ wersją – rollback (nowa wersja się nie uruchomiła poprawnie){X}\n")
            results.append((k, "ROLLBACK do poprzedniej wersji", R)); continue
        # chwila na ota_mark_app_valid() w nowej wersji
        for _ in range(10):
            if after.get("state") != "czeka_na_potwierdzenie":
                break
            time.sleep(1)
            after = get_info(host) or after
        state = after.get("state")
        if state in ("potwierdzona", "brak_otadata", "nowa"):
            col, note, res = G, "", "OK"
        elif state in ("bez_rollbacku", "nieznany"):
            col, res = Y, "OK (rollback wyłączony)"
            note = (" – działa, ale bootloader ma wyłączony rollback: zła wersja nie wróci sama do poprzedniej"
                    " (włącz 'Enable app rollback support' i wgraj raz przez USB)")
        else:
            col, res = Y, "OK, ale niepotwierdzona"
            note = " – nowa wersja nie wywołała ota_mark_app_valid(), po restarcie wróci stara!"
        print(f"   {col}działa po {dt:.0f} s: {short(after)}{note}{X}\n")
        results.append((k, res, col))

    print(f"{B}Podsumowanie{X}")
    for k, txt, col in results:
        print(f"  {k:<9}{col}{txt}{X}")


if __name__ == "__main__":
    main()