// Unit-Tests fuer die Akku-Spannungsueberwachung.

#include <unity.h>

#include <BatteryMonitor.h>

void setUp(void) {}
void tearDown(void) {}

void test_adc_to_battery(void) {
    // 2.05 V am ADC (6.4 V Batterie) -> ~6.4 V
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 6.4f, BatteryMonitor::adcMillivoltsToBattery(2050.0f));
    // 2.69 V am ADC (8.4 V Batterie) -> ~8.4 V
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 8.4f, BatteryMonitor::adcMillivoltsToBattery(2690.0f));
    // 0 V -> 0 V
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, BatteryMonitor::adcMillivoltsToBattery(0.0f));
}

void test_voltage_to_percent(void) {
    TEST_ASSERT_EQUAL_INT(100, BatteryMonitor::voltageToPercent(8.4f));
    TEST_ASSERT_EQUAL_INT(0,   BatteryMonitor::voltageToPercent(6.0f));
    TEST_ASSERT_EQUAL_INT(50,  BatteryMonitor::voltageToPercent(7.2f));
    TEST_ASSERT_EQUAL_INT(100, BatteryMonitor::voltageToPercent(9.0f));  // geklemmt
    TEST_ASSERT_EQUAL_INT(0,   BatteryMonitor::voltageToPercent(5.0f));  // geklemmt
}

void test_cutoff_hysteresis(void) {
    BatteryMonitor bm;
    TEST_ASSERT_FALSE(bm.cutoffActive());

    // unter 6.4 V -> Cutoff aktiv
    bm.update(6.2f);
    TEST_ASSERT_TRUE(bm.cutoffActive());

    // 6.6 V (zwischen Cutoff und Re-Arm) -> bleibt aktiv (Hysterese)
    bm.update(6.6f);
    TEST_ASSERT_TRUE(bm.cutoffActive());

    // 6.9 V (> 6.8 V) -> wieder frei
    bm.update(6.9f);
    TEST_ASSERT_FALSE(bm.cutoffActive());
}

void test_cutoff_reset(void) {
    BatteryMonitor bm;
    bm.update(5.0f);
    TEST_ASSERT_TRUE(bm.cutoffActive());
    bm.reset();
    TEST_ASSERT_FALSE(bm.cutoffActive());
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_adc_to_battery);
    RUN_TEST(test_voltage_to_percent);
    RUN_TEST(test_cutoff_hysteresis);
    RUN_TEST(test_cutoff_reset);
    return UNITY_END();
}
