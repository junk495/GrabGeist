// AcousticTrigger.h
// Akustische Ausloese-Schwelle (Schussknall-Trigger) fuer GrabGeist.
// Reine Logik, hardwarefrei und nativ testbar.
//
// Eingang: Spitzenwert-/Huellkurven-Signal (0..3100 mV) vom Peak-Detektor
// (siehe pcb/akustik_trigger.md). Ausloesung bei steigender Flanke ueber die
// Schwelle; Hysterese verhindert Flattern/Mehrfachausloesung. Der Peak-Hold
// dient der Kalibrierung (Pegel in mV anzeigen, Schwelle passend setzen).

#pragma once

#include <cstdint>

class AcousticTrigger {
public:
    // ADC-Vollausschlag bei 11-dB-Daempfung: 0..3,1 V.
    static constexpr float SIGNAL_MAX_MV = 3100.0f;

    // Standard-Schwelle: deutlich ueber dem Ruhepegel (~0 V), unter dem Knall.
    static constexpr float DEFAULT_THRESHOLD_MV = 400.0f;

    // Standard-Hysterese: erst unterhalb (Schwelle - Hysterese) wieder scharf.
    static constexpr float DEFAULT_HYSTERESIS_MV = 100.0f;

    // Schwelle auf den gueltigen Bereich klemmen.
    static constexpr float clampThresholdMv(float mv) {
        if (mv < 0.0f) return 0.0f;
        if (mv > SIGNAL_MAX_MV) return SIGNAL_MAX_MV;
        return mv;
    }

    // Ausloese-Schwelle setzen/abfragen (mV).
    void setThresholdMv(float mv) { thresholdMv_ = clampThresholdMv(mv); }
    float thresholdMv() const { return thresholdMv_; }

    // Hysterese setzen/abfragen (mV, >= 0).
    void setHysteresisMv(float mv) { hysteresisMv_ = (mv < 0.0f) ? 0.0f : mv; }
    float hysteresisMv() const { return hysteresisMv_; }

    // Peak-Hold-Abklingrate (mV/ms); 0 = halten bis resetPeak().
    void setPeakDecayMvPerMs(float d) { peakDecayMvPerMs_ = (d < 0.0f) ? 0.0f : d; }
    float peakDecayMvPerMs() const { return peakDecayMvPerMs_; }

    // Ein Sample verarbeiten. Liefert true genau bei der steigenden Flanke ueber
    // die Schwelle (einmal pro Ausloesung, kein Dauer-High).
    bool update(float levelMv, uint32_t nowMs) {
        currentMv_ = levelMv;

        // Peak mit Abklingrate fortschreiben (uint-Differenz ist wrap-fest).
        if (hasLast_ && peakDecayMvPerMs_ > 0.0f) {
            const uint32_t elapsed = nowMs - lastNowMs_;
            const float decay = peakDecayMvPerMs_ * static_cast<float>(elapsed);
            peakMv_ = (peakMv_ > decay) ? (peakMv_ - decay) : 0.0f;
        }
        lastNowMs_ = nowMs;
        hasLast_ = true;

        if (levelMv > peakMv_) {
            peakMv_ = levelMv;
        }

        // Edge-Trigger mit Hysterese.
        if (!above_) {
            if (levelMv >= thresholdMv_) {
                above_ = true;
                return true;
            }
            return false;
        }
        if (levelMv < thresholdMv_ - hysteresisMv_) {
            above_ = false;
        }
        return false;
    }

    // Letzter Pegel und Peak fuer die Kalibrierung.
    float currentMv() const { return currentMv_; }
    float peakMv() const { return peakMv_; }

    // Nur den Peak zuruecksetzen (Zustand bleibt erhalten).
    void resetPeak() { peakMv_ = 0.0f; }

    // Komplett zuruecksetzen (Peak + Hysterese-Zustand + Zeitreferenz).
    void reset() {
        currentMv_ = 0.0f;
        peakMv_ = 0.0f;
        above_ = false;
        hasLast_ = false;
        lastNowMs_ = 0;
    }

private:
    float thresholdMv_ = DEFAULT_THRESHOLD_MV;
    float hysteresisMv_ = DEFAULT_HYSTERESIS_MV;
    float currentMv_ = 0.0f;
    float peakMv_ = 0.0f;
    float peakDecayMvPerMs_ = 0.0f;   // 0 = halten
    bool  above_ = false;             // aktuell ueber der Schwelle (Hysterese)
    bool  hasLast_ = false;           // gueltige Zeitreferenz vorhanden
    uint32_t lastNowMs_ = 0;
};
