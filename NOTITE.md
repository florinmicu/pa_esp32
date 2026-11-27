# Control stație — notițe de lucru

Stadiul proiectului, ce urmează și întrebările deschise. Se actualizează la fiecare etapă.

## Hardware
- ESP32-WROOM (board în Arduino: „ESP32 Dev Module”, core esp32 **2.0.17**, nu se actualizează)
- Display ST7789 320×240 (Adafruit_ST7789, rotation 1) + touch XPT2046
- TDA7439 (audio), SI4703 (FM + RDS), MCP23017 (butoane + encoder), DS3231 (RTC), receptor IR, Web UI + OTA

## Git
- `main` = codul original, neatins
- `fix/etapa1-touch-display` = branch-ul de lucru

| Commit | Ce conține |
|---|---|
| `be80aba` | Codul original |
| `5b1c385` | Etapa 1: sursa se alege doar din bara de sus, seek un pas/atingere, IP centrat în Util, fără overflow la ceas când lipsește RTC, scos `TFT_eSPI` |
| `d28681b` | Bara de surse unificată (`drawSourceBar()`), folosită și în Util |

## Stadiu (28.11.2026)
- Etapa 1 compilează curat (87% flash), **netestată pe placă**.

### De testat pe placă
- [ ] În Util, schimbarea sursei din Web UI / IR (tasta 0x1F): sus rămân 5 butoane, sublinierea e corectă (și pe PCD)
- [ ] În Util, butoanele „−” nu mai schimbă sursa
- [ ] Pe ecranul principal, atingerea barei de volum nu mai schimbă sursa
- [ ] Seek ținut apăsat face un singur pas
- [ ] Fără RTC: ceasul arată `--:--:--`, fără blocări

## Etape următoare
- **Etapa 2:** ecran de calibrare touch în Util (2 cruci, salvat în NVS, detectează automat axele inversate) + mod debug care desenează o cruce unde atingi
- **Etapa 3:** o singură funcție `selectSource()` (logica e copiată în ~8 locuri), `secrets.h` pentru WiFi (parola e acum în cod), constante de layout în `layout.h`, sketch împărțit în tab-uri, zero warning-uri
- **Etapa 4:** scos `delay()` blocante (IR, `eqButtonPressed`), flash mai mic (HTML Web UI comprimat)

## Întrebări deschise
- **Touch inversat cu 180° pe unele ecrane (același display):** nu apare în codul actual, toate ecranele folosesc `mapTouch()`. S-a reparat bara veche cu 4 butoane din Util. De verificat cu crucea de debug din Etapa 2.
- **GPIO12 (receptor IR) e pin de strapping:** risc ca placa să nu booteze. Placa a avut probleme la pornire? Soluția e hardware (alt pin sau eFuse), decizia e a ta.

## Compilare din linia de comandă
Arduino cere ca folderul să aibă același nume ca `.ino`, iar compilatorul nu acceptă căi lungi. De aceea se compilează o copie:
```powershell
Copy-Item "control_statie_v41_*.ino" "$env:LOCALAPPDATA\Temp\csb\cs\cs.ino" -Force
& "$env:LOCALAPPDATA\Programs\arduino-cli\arduino-cli.exe" compile --fqbn esp32:esp32:esp32 --warnings all --build-path "$env:LOCALAPPDATA\Temp\csb\out" "$env:LOCALAPPDATA\Temp\csb\cs"
```
