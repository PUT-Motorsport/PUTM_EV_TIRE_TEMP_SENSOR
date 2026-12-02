# Tire Temperature Sensor v3.0

Firmware płytki, która bezdotykowo mierzy temperaturę opony kamerą termowizyjną **MLX90621** (16×4 piksele)
i co sekundę wysyła na **CAN** temperatury 8 stref szerokości opony.

| | |
|---|---|
| **MCU** | STM32G0C1KCT (Cortex-M0+, 16 MHz z wewnętrznego HSI) |
| **Czujnik** | MLX90621, I2C2 (SCL PA7, SDA PA12), adresy 0x50 (EEPROM) i 0x60 (RAM) |
| **CAN** | FDCAN1, izolowany transceiver ADM3057E, 1 Mbit/s (wymagane przez dokumentację biblioteki CAN) |
| **Diagnostyka** | USART5 (PB0/PB1) przez wirtualny port szeregowy ST-Linka |

## Szybki start

### 1. Pobranie projektu

```bash
git clone --recurse-submodules <adres-repozytorium>
```

### 2. Środowisko Python

Biblioteka CAN generuje kod z plików DBC za pomocą pakietu `cantools`, więc bez niego build się nie uda.

**Windows (PowerShell)**

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

**Linux**

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### 3. Build

Komendy są takie same na obu systemach. Uruchom je w terminalu VS Code z rozszerzeniem STM32Cube,
z aktywnym środowiskiem Python:

```bash
cube-cmake --preset Debug         # konfiguracja, przy pierwszym buildzie
cube-cmake --build build/Debug    # kompilacja
```

Wynik: `build/Debug/tire_temp_vs-code.elf`. Wersja Release: `--preset Release` i `build/Release`.

Bez rozszerzenia zainstaluj `arm-none-eabi-gcc`, CMake i Ninja, dodaj je do `PATH`
i użyj `cmake` zamiast `cube-cmake`.

> Generator CAN zapisuje pliki w źródłach submodułu `PUTM_EV_CAN_LIBRARY`.
> Git może więc pokazywać tam zmiany po buildzie, mimo że nie edytowano kodu.

### 4. Wgranie

Zakończ najpierw sesję debugowania w VS Code, bo trzyma ona ST-Linka.

```bash
cube programmer -c port=SWD mode=UR -w build/Debug/tire_temp_vs-code.elf -v -rst
```

Bez rozszerzenia użyj `STM32_Programmer_CLI` z STM32CubeProgrammer, z tymi samymi argumentami.

## Jak działa program

Co 1000 ms:

1. Odczyt klatki z czujnika: 64 piksele, temperatura obudowy (PTAT) i piksel kompensacyjny.
2. Przeliczenie na temperatury wg datasheetu. Współczynniki kalibracji z EEPROM czujnika są liczone raz przy starcie.
3. Podział 16 kolumn na **8 stref** (2 kolumny × 4 wiersze). W każdej strefie liczona jest mediana,
   odrzucane są piksele zimniejsze od niej o ponad 10 °C (tło, krawędź opony), a potem mediana jest liczona ponownie.
4. Wysłanie ramki CAN:

| ID | Nazwa w DBC | Dane |
|---|---|---|
| `0x02B` | `TireTemp_RR` | 8 bajtów, bajt *n* = strefa *n+1* w °C (0…254), **255 = błąd lub brak pomiaru** |

> Pozycja koła jest na sztywno ustawiona jako RR, więc każda płytka nadaje na ID `0x2B`.

**Odporność na błędy**

- Każdy transfer I2C ma timeout, a po błędzie peryferium I2C jest resetowane.
- Po 3 nieudanych pomiarach z rzędu czujnik jest inicjalizowany od nowa.
- Brown-out czujnika jest wykrywany po skasowanej fladze POR w jego konfiguracji.

## Struktura kodu

| Plik | Zawartość |
|---|---|
| `Core/Src/main.cpp` | pętla główna: pomiar → strefy → CAN |
| `Core/Src/tts_zones.c`, `Core/Inc/tts_zones.h` | piksele → 8 stref → bajty CAN |
| `Core/Src/tts_can.cpp`, `Core/Inc/tts_can.h` | transceiver (STBY), wysyłanie ramki, restart po bus-off |
| `Core/Src/mlx90621.c`, `Core/Inc/mlx90621.h` | sterownik czujnika (I2C, kalibracja, obliczenia) |
| `Core/Src/diag.c` | diagnostyka po UART, nowe komendy dodaje się w tabeli `commands` |
| `Core/Src/mcu_monitor.c`, `Core/Inc/mcu_monitor.h` | pomiar VDD i temperatury MCU przez ADC |
| `Core/Inc/main.h` | wspólny stan `tts` i deklaracje funkcji |
| `Core/Src/usart.c` | bit `SWAP` w USART5 (patrz [Podłączenie](#podłączenie)) |
| `tools/tts_check.py` | narzędzie testowe na PC |

Kod własny jest w blokach `USER CODE`, więc regeneracja z CubeMX go nie kasuje.

## Diagnostyka po UART

### Podłączenie

UART idzie przez ST-Link (złącze J3, STDC14), więc osobna przejściówka USB-UART nie jest potrzebna.
Ustawienia portu: **115200, 8N1**, bez kontroli przepływu.

| | Port | Terminal |
|---|---|---|
| **Windows** | `COMx` (numer w Menedżerze urządzeń) | PuTTY |
| **Linux** | `/dev/ttyACM0` | `picocom -b 115200 /dev/ttyACM0` |

> Na PCB v3.0 linie TX i RX są zamienione na złączu J3. Firmware odwraca je bitem `SWAP` w USART5 (`usart.c`).
> Na płytce z poprawionym PCB trzeba ten fragment usunąć.

### Co płytka wysyła sama

**Po resecie:** banner (MCU, UID, zegary, przyczyna resetu), skan I2C, self-test czujnika i start pętli.

**Co sekundę:** heartbeat.

```
#12 t=13315 sens=OK Ta=27.4 bad=0 zones=20.6,21.5,22.3,22.6,22.6,23.1,22.7,22.5 CAN=ok(ok 13 fail 0) cyc=44ms
```

| Pole | Znaczenie |
|---|---|
| `#12` | numer cyklu |
| `t` | czas od startu [ms] |
| `sens` | stan czujnika (`OK`, `I2C`, `TIMEOUT`, `POR`, `RANGE`…) |
| `Ta` | temperatura czujnika |
| `bad` | liczba złych pikseli |
| `zones` | 8 stref w °C |
| `CAN` | wynik `Send()` |
| `cyc` | czas obliczeń w cyklu |

**Co 10 s:** raport `STAN PLYTKI`.

- napięcie zasilania i temperatura MCU
- rejestry czujnika i flaga POR
- statystyki pikseli i liczniki błędów I2C
- strefy i bajty CAN
- stan kontrolera CAN (ERROR-ACTIVE/PASSIVE/BUS-OFF, liczniki TEC/REC, ostatni błąd)

### Komendy

Wysyła się **pojedynczy znak**, bez Entera. Komendy działają w trakcie pracy płytki.

| Znak | Działanie |
|---|---|
| `h` | lista komend |
| `p` | ping, odpowiedź `pong` |
| `i` | banner: MCU, UID, zegary, przyczyna resetu |
| `s` | skan magistrali I2C |
| `d` | raport stanu płytki teraz |
| `a` | auto-raport co 10 s: wyłącz/włącz |
| `f` | tabela 4×16 temperatur pikseli i strefy |
| `c` | rejestry konfiguracji i trimu czujnika |
| `t` | self-test czujnika ⚠️ |
| `r` | ponowna inicjalizacja czujnika w następnym cyklu ⚠️ |
| `q` / `n` | heartbeat: wyłącz / włącz |
| `v` / `w` | strumień klatek (`TA,` `TO,` `ZONES,` co sekundę): włącz / wyłącz |
| `x` | zrzut maszynowy jednej klatki dla `tts_check.py` |

⚠️ `t` i `r` inicjalizują czujnik od nowa, co trwa ok. 1 s, więc jedna ramka CAN nie zostanie wysłana.
Podczas jazdy lepiej ich nie używać. Pozostałe komendy wpływają tylko na to, co płytka wypisuje.

- **Czego nie da się zmienić przez UART:** ID ramki CAN, okresu pomiaru, emisyjności ani pozycji koła. To wymaga zmiany w kodzie.
- **Ustawienia nie są zapamiętywane.** Po resecie wracają domyślne: heartbeat i auto-raport włączone, strumień wyłączony.

> **Linux:** jeśli czytasz port przez `cat`, najpierw ustaw `stty -F /dev/ttyACM0 115200 raw -echo`.
> Bez tego system odsyła płytce jej własne komunikaty, a ona wykonuje litery z nich jako komendy.

## Narzędzie testowe

`tools/tts_check.py` rozmawia z płytką przez ten sam UART, wysyła komendy z tabeli wyżej i sprawdza odpowiedzi.
Nie wysyła niczego na CAN. Przed uruchomieniem zamknij terminal, bo port może mieć otwarty tylko jeden program.

Port podaje się opcją `-p`, przed nazwą komendy. Domyślny port w skrypcie to konkretny ST-Link pod Linuxem,
więc na Windowsie i przy innym ST-Linku opcja jest wymagana.

```bash
python -m serial.tools.list_ports        # lista dostępnych portów

python tools/tts_check.py -p COM5 check          # Windows
python tools/tts_check.py -p /dev/ttyACM0 check  # Linux
```

| Komenda | Działanie |
|---|---|
| `check` | pełny test (domyślna) |
| `check --warm` | dodatkowo test reakcji na ciepło dłoni |
| `check --can` | płytka w aucie: brak ACK na CAN to FAIL |
| `check --samples 20` | dłuższy test stabilności |
| `monitor` | kolorowy podgląd 4×16 na żywo (Ctrl+C kończy) |
| `dump -o ee.bin` | zapis EEPROM czujnika do pliku |

### Co sprawdza `check`

| Etap | Sprawdzenie |
|---|---|
| Komunikacja | ping/pong, poprawny MCU (DEVID 0x467) |
| I2C | czujnik odpowiada na 0x50 i 0x60 |
| Self-test | wynik testu wykonanego przez firmware |
| Stan płytki | VDD 3.3 V ±5%, temperatura MCU, flaga POR, stan kontrolera CAN |
| **Obliczenia** | skrypt liczy temperatury od zera w Pythonie ze wzorów datasheetu i porównuje je z wynikiem płytki (Ta, 64 piksele, strefy, bajty CAN) |
| Stabilność | okres pętli 1000 ms ±20 ms, czujnik OK w każdym cyklu, czas obliczeń, szum stref |
| `--warm` | po przyłożeniu dłoni temperatura rośnie o ponad 3 °C |

Każdy punkt dostaje **PASS**, **FAIL** albo **WARN** (podejrzane, ale może być normalne).
Na końcu skrypt wypisuje `WYNIK: PASS/FAIL`, a przy błędzie kończy się kodem wyjścia 1.

- **WARN przy CAN na biurku jest normalny.** Bez drugiego węzła nikt nie potwierdza ramek i kontroler przechodzi w ERROR-PASSIVE. W aucie uruchamiaj test z `--can`.
- **Skrypt parsuje tekst z `diag.c`.** Po zmianie komunikatów w firmware trzeba poprawić też parsowanie w skrypcie.

## Rozwiązywanie problemów

| Objaw | Co sprawdzić |
|---|---|
| Cisza na UART | zasilanie płytki, taśma do J3, `SWAP` w `usart.c`, ustawienia portu |
| `Nie moge otworzyc <port>` | numer portu, inny otwarty terminal (np. PuTTY) |
| `tts_check.py` nie działa mimo `pyserial` | konflikt z pakietem `serial`: `pip uninstall serial` |
| `ST-LINK error (DEV_CONNECT_ERR)` przy wgrywaniu | aktywne debugowanie w VS Code, zasilanie (programator raportuje napięcie) |
| Skan I2C: brak urządzeń | zasilanie czujnika 2.6 V, lutowanie MLX90621, pull-upy R5/R6 |
| `sens=POR` | spadek napięcia na czujniku; firmware sam zrobi ponowny init |
| `sens=RANGE` | nierealne odczyty, np. uszkodzony EEPROM czujnika |
| Strefa = 255 na CAN | czujnik nie działa albo strefa nie ma ważnych pikseli |
| CAN: rosnący TEC, ERROR-PASSIVE | brak drugiego węzła lub terminacji; w aucie błędy FORM/BIT mogą oznaczać problem z zegarem (HSI ±1%) |
| `[WARN] CAN BUS-OFF` | błędy BIT0/BIT1: zasilanie i strona izolowana transceivera, poziom STBY (PD0), okablowanie. Firmware sam restartuje kontroler co 1…8 s |

## Znane ograniczenia

- Zegar pochodzi z wewnętrznego HSI, choć na płytce jest oscylator 32 MHz (Y1 na PC14). Dla CAN lepszy byłby HSE.
- Pull-upy I2C idą do 3.3 V, a czujnik jest zasilany z 2.6 V. Do weryfikacji z datasheetem.
- Brak watchdoga (IWDG).
