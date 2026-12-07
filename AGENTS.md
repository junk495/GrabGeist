# AGENTS.md — Projektleitfaden für KI-Agenten

## Projekt
**GrabGeist**: ein Geist, der hinter einem Grabstein immer wieder hervorschaut.
Mechanik: symmetrisches, ebenes 2-DOF-5-Gelenk-Parallelgetriebe (Fünfgelenkgetriebe), angetrieben von 2 Servos.

> **Autoritative Spezifikation:** `SystemSpecification.md`
> Bei Widersprüchen gilt die Spec; bei Unklarheit nachfragen statt raten.

## Tech-Stack
- **MCU:** ESP32-S3 (`esp32-s3-devkitc1-n16r8`), Arduino-Framework
- **Build:** PlatformIO (pioarduino-Fork — die offizielle Plattform unterstützt dieses Board nicht)
- **C++:** Arduino Core 3.x → gnu++17
- **Unit-Tests:** Unity, nativ (`platform = native`)

## Zentrale Maße (als leicht anpassbare Konstanten, Einheit mm)
| Konstante | Wert | Bedeutung |
|-----------|------|-----------|
| `D`  | 65  | Abstand der beiden Servoachsen |
| `L1` | 90  | Kurbellänge (Kurbelarm) |
| `L2` | 125 | Schubstangenlänge |

Alle Maße werden als **eine zentrale, leicht anpassbare Konstante** (`constexpr float`) geführt — nicht verstreut hartkodieren.

## Verzeichnisstruktur
- `src/main.cpp` — Arduino-Sketch (Einstieg, `setup()`/`loop()`, 50-Hz-Loop)
- `src/BleUart.{h,cpp}` — BLE-UART (Nordic-UART-Service) über NimBLE (ESP32-spezifisch)
- `src/ResetLog.{h,cpp}` — persistente Reset-Diagnose (NVS) (ESP32-spezifisch)
- `lib/Kinematics/` — inverse Kinematik (pur, hardwarefrei)
- `lib/ServoController/` — Kurbelwinkel → PWM-Pulsbreite
- `lib/ServoSpeed/` — Servo-Rampe/Strombegrenzung (µs/s)
- `lib/AcousticTrigger/` — akustische Auslöse-Schwelle (Schussknall-Trigger; Edge-Trigger + Hysterese + Peak-Hold)
- `lib/CommandParser/` — Textbefehle → strukturierter `Command`
- `lib/Workspace/` — erreichbarer Arbeitsraum (Nierenform: Karte, Snap, A*-Pfad)
- `lib/Sequence/` — JSON-Ablauf (Move-/Preset-Schritte mit Speed + Haltezeit; Flags `loop`/`autostart`/`acousticTrigger`)
- `lib/Point/` — gemeinsamer 2D-Punkt-Typ (`struct Point`, Header-only)
- `test/` — native Unit-Tests (Unity)
- `tools/test_gui.html` — BLE-Testoberfläche (Referenz; durch die PWA `GrabGeistApp` ersetzt)
- `SystemSpecification.md` — Spezifikation (autoritativ)
- `kinematik_konzept.md` — IK-Briefing (Maße, Formeln, Beispiel)
- `steuerung_konzept.md` — Steuerungskonzept (Tasten/BLE/Joystick/Web)
- `platformio.ini` — Build-/Test-Konfiguration

## Kommandos
- Build:  `pio run -e esp32s3`
- Upload: `pio run -e esp32s3 -t upload`
- Tests:  `pio test -e test`

## Konventionen
- Winkel intern in **Radiant**; Umrechnung auf Grad/PWM erst im `ServoController`.
- Datenfluss: Eingabe (`BleUart`) → `CommandParser`/`Sequence` → `Workspace` → `Kinematics` → `ServoController` → LEDC; Bewegung über Wegpunkt-Folge + `ServoSpeed`-Rampe.
- Wiederverwendbare/testbare Logik in `lib/`; ESP32-spezifischer Code (BLE, LEDC) in `src/`.
- IK-Solver `calculateIK(x, y, &thetaL, &thetaR)` ist **bimodal** (Knie nach außen + Over-Center) und lehnt ungültige/kollidierende Koordinaten mit `false` ab (siehe Spec §4).

## Betriebsmodi (Trigger vs. Autostart)
- Abläufe (`Sequence`) haben drei Flags: `loop` (Schleife), `autostart` (sofort nach
  Boot starten) und `acousticTrigger` (per Schussknall starten).
- **Akustik-Trigger** (`acousticTrigger`): wartet auf den Knall (GPIO1, Schwelle über
  `TRIG`), piept einmal (Buzzer GPIO38) und startet den Ablauf. Nach Ablauf-Ende
  (`loop = false`) ist der Trigger wieder scharf.
- **Autostart** (`autostart`): startet den Ablauf **sofort beim Boot** — für den
  Dauerbetrieb ohne App/Trigger und als „Resume nach Reset“. Prüft **keine** BLE-Verbindung.
- Beide teilen sich den `seqActive`-Lockout: läuft der Ablauf bereits, startet keiner von
  beiden neu. Für „auf Knall warten“ also `acousticTrigger` an und `autostart` aus.
- Nach Reset lädt die Firmware den letzten Ablauf (`/sequence.json`) und die Schwelle
  (NVS) automatisch wieder — die Konfiguration übersteht Resets und Batteriewechsel.

## App (getrenntes Repo)
- Die Bedienoberfläche ist eine **PWA im Repo `GrabGeistApp`** (Web Bluetooth, Nordic UART Service) — nicht in diesem Repo.
- **BLE-Textprotokoll** (UUIDs + Befehle `MOVE`/`PEEK`/`RAW`/`MAP`/`STATUS`/`SEQ_*`/`TRIG`/`LEVEL`/`LEVELSTREAM`/`BUZZ`/`BATTERY`/…) ist der **Vertrag** zwischen App und Firmware; bei Änderung **beide Repos** anpassen.
- WiFi/`ApiServer` und die alte Web-UI sind entfernt; Bedienung nur über die PWA.
