# Tire Temperature Sensor v3.0 — firmware

Płytka mierzy temperaturę opony bezdotykowo kamerą termowizyjną **MLX90621** (16×4 piksele)
i co sekundę wysyła wynik na magistralę **CAN** jako 8 stref szerokości opony.

- MCU: STM32G0C1KCT (Cortex-M0+, 16 MHz z wewnętrznego HSI)
- Czujnik: MLX90621 po I2C2 (SCL PA7, SDA PA12), adresy 0x50 (EEPROM) i 0x60 (RAM)
- CAN: FDCAN1 → izolowany transceiver ADM3057E, 1 Mbit/s
- Diagnostyka: UART (USART5, PB0/PB1) przez wirtualny port szeregowy ST-Linka

## Jak działa program

Co 1000 ms:

1. Odczyt klatki z czujnika: 64 piksele + temperatura obudowy (PTAT) + piksel kompensacyjny.
2. Przeliczenie na temperatury wg datasheetu MLX90621. Współczynniki kalibracji
   z EEPROM czujnika są liczone raz przy starcie.
3. Podział 16 kolumn na **8 stref** (po 2 kolumny × 4 wiersze). W każdej strefie liczona jest mediana,
   potem odrzucane są piksele zimniejsze od niej o ponad 10 °C (tło, krawędź opony) i liczona jest mediana jeszcze raz.
4. Wysłanie ramki CAN:

| ID | Nazwa w DBC | Dane |
|---|---|---|
| `0x02B` | `TireTemp_RR` | 8 bajtów, bajt *n* = strefa *n+1* w °C (0…254), **255 = błąd/brak pomiaru** |

Odporność na błędy:
- Każdy transfer I2C ma timeout. Po błędzie peryferium I2C jest resetowane.
- Po 3 nieudanych pomiarach z rzędu czujnik jest inicjalizowany od nowa.
- Wykrywany jest brown-out czujnika (skasowana flaga POR w jego konfiguracji).

> Pozycja koła jest na sztywno ustawiona jako RR. Każda płytka nadaje na ID 0x2B.

## Struktura kodu

| Plik | Zawartość |
|---|---|
| `Core/Src/main.cpp` | pętla główna: pomiar → strefy → CAN |
| `Core/Src/mlx90621.c`, `Core/Inc/mlx90621.h` | sterownik czujnika (I2C, kalibracja, obliczenia) |
| `Core/Src/diag.c` | cała diagnostyka po UART |
| `Core/Inc/main.h` | wspólny stan `tts` i deklaracje funkcji (sekcje `USER CODE`) |
| `Core/Src/usart.c` | bit `SWAP` w USART5 (patrz niżej) |
| `tools/tts_check.py` | narzędzie testowe na PC |

Kod własny jest w blokach `USER CODE`, więc regeneracja z CubeMX go nie kasuje.

## Budowanie i wgrywanie

Potrzebne: `arm-none-eabi-gcc`, CMake, Ninja, Python z pakietem **`cantools`**.
Biblioteka CAN generuje z niego kod z pliku DBC. Bez tego pakietu build na czystym repo się nie uda.

```bash
pip install cantools pyserial
cmake --preset Debug
cmake --build build/Debug
```

Wgranie (VS Code nie może mieć w tym czasie aktywnej sesji debugowania, bo ta trzyma ST-Linka):

```bash
~/.local/share/stm32cube/bundles/programmer/2.23.0/bin/STM32_Programmer_CLI \
    -c port=SWD mode=UR -w build/Debug/tire_temp_vs-code.elf -v -rst
```

## Diagnostyka po UART

### Podłączenie

UART idzie przez ST-Link (złącze J3, STDC14). Osobna przejściówka USB-UART nie jest potrzebna.

- Port: `/dev/ttyACM0` (albo `/dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_...`)
- Ustawienia: **115200, 8N1**, bez kontroli przepływu
- Terminal: PuTTY, `picocom -b 115200 /dev/ttyACM0` albo `screen /dev/ttyACM0 115200`

> Na PCB v3.0 linie TX i RX są zamienione na złączu J3. Firmware odwraca je z powrotem
> bitem `SWAP` w USART5 (`usart.c`). Na płytce z poprawionym PCB trzeba ten fragment usunąć.

### Co płytka wysyła sama

Po resecie:
- banner: MCU, UID, zegary, przyczyna resetu;
- skan I2C;
- self-test czujnika;
- start pętli.

Potem:

- **co sekundę heartbeat:**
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

- **co 10 s raport stanu** (`STAN PLYTKI`):
  - napięcie zasilania i temperatura MCU (wewnętrzny ADC);
  - rejestry czujnika i flaga POR;
  - statystyki pikseli;
  - liczniki błędów I2C;
  - strefy i bajty CAN;
  - stan kontrolera CAN: ERROR-ACTIVE/PASSIVE/BUS-OFF, liczniki TEC/REC, ostatni błąd.

### Komendy

Wysyła się **pojedynczy znak**, bez Entera. Komendy działają w trakcie pracy płytki.

| Znak | Działanie |
|---|---|
| `h` | lista komend |
| `p` | ping, odpowiedź `pong` (test, czy płytka odbiera) |
| `i` | banner: MCU, UID, zegary, przyczyna resetu |
| `s` | skan magistrali I2C |
| `d` | raport stanu płytki teraz |
| `a` | auto-raport co 10 s wyłącz/włącz |
| `f` | tabela 4×16 temperatur pikseli + strefy |
| `c` | odczyt rejestrów konfiguracji i trimu czujnika |
| `t` | self-test czujnika |
| `r` | ponowna inicjalizacja czujnika w następnym cyklu |
| `q` / `n` | heartbeat wyłącz / włącz |
| `v` / `w` | strumień klatek (`TA,` `TO,` `ZONES,` co sekundę) włącz / wyłącz |
| `x` | zrzut maszynowy jednej klatki (EEPROM, surowe dane, wyniki) dla `tts_check.py` |

### Czy komendy zmieniają działanie programu?

Większość zmienia tylko to, **co płytka wypisuje**. Pomiar i dane wysyłane na CAN zostają takie same.

- `q`/`n`, `v`/`w`, `a`: tylko wydruki.
- `r` i `t` **ingerują w pomiar**. Obie inicjalizują czujnik od nowa, co trwa ok. 1 s
  (trzeba poczekać na pierwszą klatkę). W tym czasie wypada jeden cykl, więc jedna ramka CAN
  nie zostanie wysłana. Na postoju nie ma to znaczenia. Podczas jazdy lepiej ich nie używać.
- Nie da się przez UART zmienić ID ramki CAN, okresu pomiaru, emisyjności ani
  pozycji koła. To wymaga zmiany w kodzie.
- **Ustawienia nie są zapamiętywane.** Po resecie wracają domyślne: heartbeat ON, auto-raport ON, strumień OFF.

> Jeśli czytasz port przez `cat`, najpierw ustaw `stty -F /dev/ttyACM0 115200 raw -echo`.
> Bez tego Linux odsyła płytce jej własne komunikaty, a ona wykonuje litery z nich jako komendy.

## Narzędzie testowe `tools/tts_check.py`

Program na PC, który rozmawia z płytką przez ten sam UART. Wysyła komendy z tabeli wyżej
i sprawdza odpowiedzi. **Nie wysyła niczego na CAN.** Płytka nadaje na CAN sama, niezależnie od skryptu.

Wymaga `pyserial`. Przed uruchomieniem zamknij PuTTY, bo port może mieć otwarty tylko jeden program.

```bash
python3 tools/tts_check.py                     # pełny test (to samo co: check)
python3 tools/tts_check.py check --warm        # + test reakcji na ciepło dłoni
python3 tools/tts_check.py check --can         # płytka w aucie: brak ACK na CAN = FAIL
python3 tools/tts_check.py check --samples 20  # dłuższy test stabilności
python3 tools/tts_check.py monitor             # kolorowy podgląd 4×16 na żywo (Ctrl+C = koniec)
python3 tools/tts_check.py dump -o ee.bin      # zapis EEPROM czujnika do pliku
python3 tools/tts_check.py -p /dev/ttyUSB0     # inny port
```

### Co sprawdza `check`

| Etap | Sprawdzenie |
|---|---|
| Komunikacja | ping/pong, poprawny MCU (DEVID 0x467) |
| I2C | czujnik odpowiada na 0x50 i 0x60 |
| Self-test | wynik testu wykonanego przez firmware |
| Stan płytki | VDD 3.3 V ±5%, temperatura MCU, flaga POR czujnika, stan kontrolera CAN |
| **Obliczenia** | skrypt pobiera EEPROM i surową klatkę (`x`), **liczy temperatury od zera w Pythonie** ze wzorów datasheetu i porównuje z wynikiem płytki (Ta, 64 piksele, strefy, bajty CAN) |
| Stabilność | okres pętli 1000 ms ±20 ms, czujnik OK w każdym cyklu, czas obliczeń, szum stref |
| `--warm` | czy po przyłożeniu dłoni temperatura rośnie o ponad 3 °C |

Każdy punkt dostaje **PASS**, **FAIL** albo **WARN** (podejrzane, ale może być normalne).
Na końcu skrypt wypisuje `WYNIK: PASS/FAIL`, a przy błędzie kończy się kodem wyjścia 1.

**WARN przy CAN na biurku jest normalny.** Bez drugiego węzła nikt nie potwierdza ramek
(błąd ACK) i kontroler przechodzi w ERROR-PASSIVE. W aucie uruchamiaj z `--can`.
Wtedy brak ACK jest liczony jako błąd.

> Skrypt parsuje tekst wypisywany przez `diag.c`. Po zmianie komunikatów w firmware
> trzeba poprawić też parsowanie w skrypcie.

## Rozwiązywanie problemów

| Objaw | Co sprawdzić |
|---|---|
| Cisza na UART | zasilanie płytki, taśma do J3, czy w `usart.c` jest `SWAP`, ustawienia portu 115200 8N1 |
| `Nie moge otworzyc /dev/ttyACM0` | zamknij PuTTY lub inny terminal |
| `ST-LINK error (DEV_CONNECT_ERR)` przy wgrywaniu | zatrzymaj debugowanie w VS Code, sprawdź zasilanie (programator raportuje napięcie) |
| Skan I2C: brak urządzeń | zasilanie czujnika 2.6 V, lutowanie MLX90621, pull-upy R5/R6 |
| `sens=POR` | spadek napięcia na czujniku, firmware zrobi ponowny init sam |
| `sens=RANGE` | nierealne odczyty, np. uszkodzony EEPROM czujnika |
| Strefa = 255 na CAN | czujnik nie działa albo strefa nie ma ważnych pikseli |
| CAN: rosnący TEC, ERROR-PASSIVE | brak drugiego węzła lub terminacji. W aucie błędy FORM/BIT mogą oznaczać problem z zegarem (HSI ±1%) |

## Znane ograniczenia

- Zegar z wewnętrznego HSI, choć na płytce jest oscylator 32 MHz (Y1 na PC14). Dla CAN 1 Mbit lepszy byłby HSE.
- STBY_CAN (PD0) nie jest sterowany przez firmware, pin wisi w powietrzu. CAN działa,
  ale warto ustawić PD0 w CubeMX jako wyjście w stanie niskim (tryb normalny transceivera).
- Pull-upy I2C idą do 3.3 V, a czujnik jest zasilany z 2.6 V. Do weryfikacji z datasheetem.
- Brak watchdoga (IWDG).
