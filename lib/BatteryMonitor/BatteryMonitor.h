// BatteryMonitor.h
// Akku-Spannungsueberwachung (2S LiPo, Spannungsteiler 100k/47k).
// Reine Mathematik + Zustandslogik, hardwarefrei und nativ testbar.
//
// - Teiler: V_ADC = V_BAT * 47 / (100 + 47)  ->  V_BAT = V_ADC * 147/47 = V_ADC * 3.128
// - Cutoff bei < 6.4 V (~3.2 V/Zelle); Hysterese: wieder frei erst ab > 6.8 V.
// - Ladezustand: linear 6.0 V (0 %) .. 8.4 V (100 %).

#pragma once

class BatteryMonitor {
public:
    static constexpr float CUTOFF_V       = 6.4f;    // Cutoff-Schwelle
    static constexpr float REARM_V        = 6.8f;    // Hysterese (Re-Arm)
    static constexpr float FULL_V         = 8.4f;    // 100 %
    static constexpr float EMPTY_V        = 6.0f;    // 0 %
    static constexpr float DIVIDER_FACTOR = 3.141f;  // kalibriert (nominal 3.128 aus 100k/47k; ~0,4 % Korrektur)

    // ADC-Millivolt (nach Teiler) -> Batteriespannung in Volt.
    static float adcMillivoltsToBattery(float adcMv) {
        return adcMv / 1000.0f * DIVIDER_FACTOR;
    }

    // Batteriespannung in Volt -> Ladezustand 0..100 %.
    static int voltageToPercent(float vBat) {
        if (vBat >= FULL_V)  return 100;
        if (vBat <= EMPTY_V) return 0;
        return (int)((vBat - EMPTY_V) / (FULL_V - EMPTY_V) * 100.0f + 0.5f);
    }

    // Zustand aktualisieren (merkt sich die Hysterese).
    void update(float vBat) {
        _cutoff = _cutoff ? (vBat < REARM_V) : (vBat < CUTOFF_V);
    }

    bool cutoffActive() const { return _cutoff; }

    void reset() { _cutoff = false; }

private:
    bool _cutoff = false;
};
