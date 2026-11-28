# Control stație — notițe de lucru

Stadiul proiectului, ce urmează și întrebările deschise. Se actualizează la fiecare etapă.

## Hardware
- ESP32-WROOM (board în Arduino: „ESP32 Dev Module”, core esp32 **2.0.17**, nu se actualizează), pe COM7 la PC
- Display ST7789 320×240 (Adafruit_ST7789, rotation 1) + touch XPT2046
- TDA7439 (audio), SI4703 (FM + RDS), MCP23017 (butoane + encoder), DS3231 (RTC), receptor IR, Web UI + OTA

## Rețea și legături
| Ce | Unde |
|---|---|
| ESP (stația) | 192.168.7.213 (rezervare DHCP), `http://flo-amp.local` |
| PC (foobar) | **192.168.7.77**, rezervare DHCP pe MAC `04:92:26:D2:B0:5A` (adaptorul `vEthernet (New Virtual Switch)`, switch Hyper-V External) |
| Moode (Pi 4B) | 192.168.7.226, `moode.local`. Legat de ESP **prin UART** (ESP RX=25, TX=27, 115200), nu prin rețea |

**Lanțul foobar:** ESP → `GET http://192.168.7.77:8765/state` → `windows_foobar_bridge.py` → Beefweb (plugin foobar, port 8880).
- Bridge-ul pornește din task-ul Windows **`foobar_bridge`**: la logare, `pythonw.exe`, din acest folder.
  Repornire după modificări în `.py` (fără admin): `Stop-ScheduledTask foobar_bridge; Start-ScheduledTask foobar_bridge`.
- ESP-ul face polling-ul într-un task separat (`ENABLE_PC_BRIDGE_POLLING 1`), nu în `loop()`.
- **Squeezelite-X / LMS:** player-ul de pe PC e comandat de serverul **Lyrion (LMS)** de pe NAS, `192.168.7.100:9000`
  (`bridge_core/backends/lms.py`, JSON-RPC). Autentificarea serverului e dezactivată (Settings → Server → Security);
  dacă o reactivezi, pune `LMS_USER` / `LMS_PASSWORD` ca variabile de mediu pentru task-ul bridge-ului.
  Player-ul e găsit automat după IP-ul acestui PC, deci redenumirea lui nu strică nimic.
- **Nu doar foobar:** dacă foobar nu redă, `/state` ia info din **sesiunea media Windows** (YouTube în browser,
  Spotify, ...) prin `bridge_core/backends/smtc.py`; câmpul „extra” = numele aplicației (ex. „Edge”), iar
  Prev/Play/Next merg la aceeași aplicație. Necesită pachetul Python **`winsdk`** (instalat în Python 3.11 al
  bridge-ului: `py -3.11 -m pip install winsdk`); fără el, bridge-ul merge doar cu foobar.

**Web UI (`http://192.168.7.213`):** serverul `WebServer` servește o conexiune odată. `FastWebServer` (subclasă,
biblioteca nemodificată) închide după 300 ms conexiunile pe care nu vine nimic (preconnect-ul browserului bloca
totul ~5 s), `TCP_NODELAY` e activ, pagina se trimite bucată cu bucată verificat, cu ETag (reîncărcare = 304).
Pagina cere starea la 3 s. Măsurat: pagina 0,4–2,3 s, `/api/v2/state` ~66 ms.

**VU meter (PCD, coloana din dreapta):** bridge-ul citește nivelul ieșirii audio implicite din Windows
(`bridge_core/win_peak_meter.py`, fără biblioteci noi) și îl trimite prin UDP la ESP, port 4210, 40 pachete/s
(`bridge_core/vu_sender.py`, format `VU2`). Pur decorativ: scala e auto-adaptivă la fiecare melodie.
- Reglaj aspect pe PC (efect imediat după repornirea bridge-ului): `AUTO_CENTER`, `AUTO_SPAN_DEV`, `AUTO_KNEE` în `vu_sender.py`.
- Reglaj pe ESP (necesită recompilare): constantele `VU_*` (poziție, culori, gravitație, vârf).
- Diagnostic: `http://192.168.7.213/api/v2/state` → `diag.vu.packets`, `diag.vu.maxLoopGapMs`, `diag.pc.okCount/failCount`.
- Răspunsul are forma `STAT|stare|titlu|artist|extra`; comenzile sunt `/cmd?c=PREV|PLAYPAUSE|NEXT`.
- ESP-ul **nu face polling în standby**. IP-ul PC-ului e scris în cod (`PC_BRIDGE_HOST`).

## Git
- Repo: acest folder, remote `origin` = GitHub `florinmicu/pa_esp32` (**fără push** până nu se decide)
- `main` = istoricul vechi, neatins
- `fix/etapa1-touch-display` = Etapa 1 + failsafe (= tag `stable-2026-11-28`)
- `feature/vu-meter` = VU meter + reparații PCD (titlu, derulare cu pauze, polling robust), pornit din stable

| Commit | Ce conține |
|---|---|
| `8b9b9ff` | Starea de lucru din iunie 2026 (era necomisă) |
| `7fee87c` | Etapa 1: sursa doar din bara de sus, seek un pas/atingere, IP centrat în Util, fără overflow la ceas fără RTC, scos `TFT_eSPI` |
| `8f745eb` | Bara de surse unificată (`drawSourceBar()`), folosită și în Util |
| `e60d4b7` | Failsafe periferice lipsă: filtru touch + banner TOUCH, watchdog loop 60 s, motivul de reset la boot |
| `17e8ad5` | Sketch redenumit `control_statie.ino` (și folderul `control_statie`) |
| `7c5bd58` | Standby/Util: iconița de transport nu mai șterge ziua/data și butoanele „−” |

**Versiune stabilă curentă:** tag `stable-2026-11-28-spectrum` (commit `f40e9e1`): analizor de spectru stereo
(atinge coloana ca să comuți VU ↔ analizor) + watchdog de rețea. Binarele în `backup-firmware/stable-2026-11-28-spectrum/`.

**Analizorul** se calculează pe PC (`bridge_core/spectrum_sender.py`: captură WASAPI loopback + FFT, pachete `VS2`
= 12 benzi L + 12 benzi R, pe același port UDP). Pe ecran: L sus, R jos, bas→înalte, fiecare bandă urcă de jos.
Numărul de benzi se schimbă din `BAND_EDGES`, fără reîncărcarea firmware-ului.
Necesită pachetele Python `numpy` și `PyAudioWPatch`.

⚠️ **Socket-ul UDP al măsurătorilor trebuie să rămână deschis permanent.** Închiderea lui când nu e afișat
ecranul PCD a lăsat măsurătoarea moartă (stop()/begin() repetat nu mai leagă portul).

**Watchdog-uri:** cod (60 s, `LOOP_WDT_TIMEOUT_S`) și rețea (`WIFI_DOWN_REBOOT_MS`, 10 min, doar din standby).

**Anterioare:** `stable-2026-11-28-badge` (`f4cfa21`), `-lms` (`227bdfc`), `-web` (`4e19f40`), `-vu` (`d42268d`).

**Anterioare:** `stable-2026-11-28-web` (`4e19f40`, Web UI fluid + YouTube), `stable-2026-11-28-vu` (`d42268d`, VU meter).
Binarele fiecăreia sunt în folderul cu același nume din `backup-firmware/`.

**Versiune stabilă anterioară:** tag `stable-2026-11-28` (commit `6677062`), fără VU. Binarele ei sunt în `backup-firmware/stable-2026-11-28/`.
Ca să revii la ea în cod: `git switch --detach stable-2026-11-28`.
Ca s-o pui direct pe placă, fără compilare (din folderul `backup-firmware\stable-2026-11-28`):
`esptool --chip esp32 --port COM7 --baud 921600 write_flash 0x1000 control_statie.ino.bootloader.bin 0x8000 control_statie.ino.partitions.bin 0xe000 boot_app0.bin 0x10000 control_statie.ino.bin`

Backup firmware de dinainte de modificări: `backup-firmware/flash_full_4MB_20261128_0822.bin` (exclus din Git, conține parola WiFi din NVS).
Restaurare: `esptool --chip esp32 --port COM7 write_flash 0x0 <fisier.bin>`

## Stadiu (28.11.2026)
- Ultima versiune (`7c5bd58`) e **pe placă** și bootează curat, cu TDA7439 și SI4703 nelegate.
- ✅ ESP-ul vede foobar (titlu, stare play).

### De testat pe placă
- [ ] Standby: ziua („Sambata”) și data apar întregi
- [ ] Butoanele de transport (Prev / Play-Pause / Next) controlează foobar pe PCD
- [ ] În Util, schimbarea sursei din Web UI / IR (tasta 0x1F): sus rămân 5 butoane, sublinierea e corectă (și pe PCD)
- [ ] În Util, butoanele „−” nu mai schimbă sursa și nu dispar
- [ ] Pe ecranul principal, atingerea barei de volum nu mai schimbă sursa
- [ ] Seek ținut apăsat face un singur pas (cu modul radio legat)
- [ ] Fără RTC: ceasul arată `--:--:--`, fără blocări

## Etape următoare
- **Etapa 2:** ecran de calibrare touch în Util (2 cruci, salvat în NVS, detectează automat axele inversate) + mod debug care desenează o cruce unde atingi
- **Etapa 3:** o singură funcție `selectSource()` (logica e copiată în ~8 locuri), `secrets.h` pentru WiFi (parola e acum în cod), IP-ul PC-ului configurabil din Web UI (NVS), constante de layout în `layout.h`, sketch împărțit în tab-uri, zero warning-uri. Există și documentele `REFACTOR_*.md` cu arhitectura țintă.
- **Etapa 4:** scos `delay()` blocante (IR, `eqButtonPressed`), flash mai mic (HTML Web UI comprimat)

## Întrebări deschise
- **Touch inversat cu 180° pe unele ecrane (același display):** nu apare în codul actual, toate ecranele folosesc `mapTouch()`. S-a reparat bara veche cu 4 butoane din Util. De verificat cu crucea de debug din Etapa 2.
- **GPIO12 (receptor IR) e pin de strapping:** risc ca placa să nu booteze. Placa a avut probleme la pornire? Soluția e hardware (alt pin sau eFuse).
- **Push pe GitHub** și ce facem cu `main` (merge al branch-ului de lucru).
- Folderul-copie vechi `Documents\Claude\Control statie dec 2026` nu mai e folosit și poate fi șters.

## Compilare și încărcare din linia de comandă
Compilatorul ESP32 nu acceptă căi lungi sau cu spații, de aceea se compilează o copie cu cale scurtă:
```powershell
New-Item -ItemType Directory -Force "$env:LOCALAPPDATA\Temp\csb\cs" | Out-Null
Copy-Item "control_statie.ino" "$env:LOCALAPPDATA\Temp\csb\cs\cs.ino" -Force
& "$env:LOCALAPPDATA\Programs\arduino-cli\arduino-cli.exe" compile --fqbn esp32:esp32:esp32 --warnings all --build-path "$env:LOCALAPPDATA\Temp\csb\out" "$env:LOCALAPPDATA\Temp\csb\cs"
& "$env:LOCALAPPDATA\Programs\arduino-cli\arduino-cli.exe" upload -p COM7 --fqbn esp32:esp32:esp32 --input-dir "$env:LOCALAPPDATA\Temp\csb\out"
```
Din Arduino IDE: deschizi direct `control_statie.ino`, placa „ESP32 Dev Module”.
