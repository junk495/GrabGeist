// features.h — GrabGeist Feature-Flags.
//
// Schaltet PCB-Komponenten ein/aus, die im Testaufbau (noch) nicht vorhanden sind.
// 0 = aus (fehlt im Testaufbau, blockiert nichts), 1 = an (PCB vorhanden).
//
// Reine Logik (lib/) ist davon unabhaengig; diese Flags steuern nur den
// Hardware-Zugriff in src/main.cpp.

#pragma once

#define FEATURE_RGB_LED          1   // on-board WS2812 (GPIO48) — auf dem DevKit immer da
#define FEATURE_BATTERY_MONITOR  1   // Akku-Teiler (GPIO6) — Elektronik aufgebaut
#define FEATURE_ACOUSTIC_TRIGGER 1   // Schussknall-Trigger (GPIO1) — Elektronik aufgebaut
#define FEATURE_BUZZER           1   // Melodie-Buzzer (GPIO38) — Elektronik aufgebaut
#define FEATURE_CAN              0   // CAN-Bus (GPIO21/47) — erst mit PCB
#define FEATURE_SG90             0   // Zusatz-Servo (GPIO8) — erst mit PCB
