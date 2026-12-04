// Unit-Tests fuer die akustische Ausloese-Schwelle (AcousticTrigger).

#include <unity.h>

#include <AcousticTrigger.h>

void setUp(void) {}
void tearDown(void) {}

void test_clamp_threshold(void) {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, AcousticTrigger::clampThresholdMv(-10.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3100.0f, AcousticTrigger::clampThresholdMv(99999.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1500.0f, AcousticTrigger::clampThresholdMv(1500.0f));
}

void test_defaults(void) {
    AcousticTrigger t;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, AcousticTrigger::DEFAULT_THRESHOLD_MV, t.thresholdMv());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, AcousticTrigger::DEFAULT_HYSTERESIS_MV, t.hysteresisMv());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, t.currentMv());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, t.peakMv());
}

void test_set_threshold_clamped(void) {
    AcousticTrigger t;
    t.setThresholdMv(2000.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2000.0f, t.thresholdMv());
    t.setThresholdMv(-5.0f);          // unterer Anschlag
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, t.thresholdMv());
    t.setThresholdMv(99999.0f);       // oberer Anschlag
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3100.0f, t.thresholdMv());
}

void test_edge_trigger_single_fire(void) {
    AcousticTrigger t;
    t.setThresholdMv(1000.0f);

    TEST_ASSERT_FALSE(t.update(100.0f, 0));    // unter Schwelle
    TEST_ASSERT_TRUE(t.update(1200.0f, 1));    // steigende Flanke -> feuert
    TEST_ASSERT_FALSE(t.update(1500.0f, 2));   // weiter drueber -> kein 2. Mal
    TEST_ASSERT_FALSE(t.update(1200.0f, 3));   // immer noch drueber
}

void test_hysteresis_rearm(void) {
    AcousticTrigger t;
    t.setThresholdMv(1000.0f);
    t.setHysteresisMv(200.0f);

    TEST_ASSERT_TRUE(t.update(1200.0f, 0));    // feuert
    // 900 mV liegt unter der Schwelle, aber ueber (Schwelle - Hysterese = 800).
    TEST_ASSERT_FALSE(t.update(900.0f, 1));    // noch nicht wieder scharf
    TEST_ASSERT_FALSE(t.update(1200.0f, 2));   // kein Feuern im Hysterese-Fenster
    TEST_ASSERT_FALSE(t.update(700.0f, 3));    // unterhalb 800 -> wieder scharf
    TEST_ASSERT_TRUE(t.update(1200.0f, 4));    // erneutes Feuern
}

void test_peak_hold(void) {
    AcousticTrigger t;
    t.update(100.0f, 0);
    t.update(500.0f, 1);
    t.update(300.0f, 2);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 500.0f, t.peakMv());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 300.0f, t.currentMv());
}

void test_peak_decay(void) {
    AcousticTrigger t;
    t.setPeakDecayMvPerMs(100.0f);   // 100 mV/ms
    t.update(1000.0f, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1000.0f, t.peakMv());
    // Nach 5 ms: 1000 - 5*100 = 500 mV (kein neues Sample ueber dem Peak).
    t.update(200.0f, 5);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 500.0f, t.peakMv());
}

void test_reset_peak(void) {
    AcousticTrigger t;
    t.update(800.0f, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 800.0f, t.peakMv());
    t.resetPeak();
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, t.peakMv());
    t.update(200.0f, 1);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 200.0f, t.peakMv());
}

void test_reset_state(void) {
    AcousticTrigger t;
    t.setThresholdMv(1000.0f);
    t.update(1200.0f, 0);           // feuert -> above_ = true
    t.reset();
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, t.peakMv());
    // Nach reset wieder "scharf" (above_ = false), Schwelle bleibt erhalten.
    TEST_ASSERT_TRUE(t.update(1200.0f, 1));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_clamp_threshold);
    RUN_TEST(test_defaults);
    RUN_TEST(test_set_threshold_clamped);
    RUN_TEST(test_edge_trigger_single_fire);
    RUN_TEST(test_hysteresis_rearm);
    RUN_TEST(test_peak_hold);
    RUN_TEST(test_peak_decay);
    RUN_TEST(test_reset_peak);
    RUN_TEST(test_reset_state);
    return UNITY_END();
}
