#include <unity.h>

#include "hal/mock/mock_can.hpp"
#include "hal/mock/mock_clock.hpp"
#include "sensors/power_module/power_module.hpp"

using namespace hal;
using namespace sensors;

namespace {

// IEEE-754 float16 constants used in tests:
//   24.0f  -> sign=0, exp=19 (0x13), mant=0x200 -> 0x4E00
//   15.5f  -> sign=0, exp=18 (0x12), mant=0x3C0 -> 0x4BC0
//   25.25f -> sign=0, exp=19 (0x13), mant=0x250 -> 0x4E50
//   -2.5f  -> sign=1, exp=16 (0x10), mant=0x100 -> 0xC100
//   NaN    -> 0x7E00
constexpr uint16_t F16_24_0 = 0x4E00U;
constexpr uint16_t F16_15_5 = 0x4BC0U;
constexpr uint16_t F16_25_25 = 0x4E50U;
constexpr uint16_t F16_NEG_2_5 = 0xC100U;
constexpr uint16_t F16_NAN = 0x7E00U;

uint32_t makeDroneCanId(uint8_t priority, uint16_t type_id, uint8_t node_id) {
    return (static_cast<uint32_t>(priority) << 24) |
           (static_cast<uint32_t>(type_id) << 8) |
           static_cast<uint32_t>(node_id);
}

CanFrame makeNodeStatusFrame(
    uint8_t node_id, uint32_t uptime_s, uint8_t health, uint8_t mode, uint8_t tid = 0) {
    CanFrame frame{};
    frame.id = makeDroneCanId(16, PM08_NODE_STATUS_TYPE_ID, node_id);
    frame.length = 8;
    frame.data[0] = static_cast<uint8_t>(uptime_s & 0xFFU);
    frame.data[1] = static_cast<uint8_t>((uptime_s >> 8) & 0xFFU);
    frame.data[2] = static_cast<uint8_t>((uptime_s >> 16) & 0xFFU);
    frame.data[3] = static_cast<uint8_t>((uptime_s >> 24) & 0xFFU);
    frame.data[4] = static_cast<uint8_t>(((health & 0x03U) << 6) | ((mode & 0x07U) << 3));
    frame.data[7] = static_cast<uint8_t>(0xC0U | (tid & 0x1FU));
    return frame;
}

CanFrame makeCircuitStatusFrame(
    uint8_t node_id, uint16_t voltage_f16, uint16_t current_f16, uint32_t ts_us, uint8_t tid = 0) {
    CanFrame frame{};
    frame.id = makeDroneCanId(16, PM08_CIRCUIT_STATUS_TYPE_ID, node_id);
    frame.length = 8;
    frame.received_at_us = ts_us;
    frame.data[2] = static_cast<uint8_t>(voltage_f16 & 0xFFU);
    frame.data[3] = static_cast<uint8_t>((voltage_f16 >> 8) & 0xFFU);
    frame.data[4] = static_cast<uint8_t>(current_f16 & 0xFFU);
    frame.data[5] = static_cast<uint8_t>((current_f16 >> 8) & 0xFFU);
    frame.data[7] = static_cast<uint8_t>(0xC0U | (tid & 0x1FU));
    return frame;
}

void injectBatteryInfo(
    MockCan& can, uint8_t node_id, uint16_t voltage_f16, uint16_t current_f16,
    uint32_t ts_us, uint8_t tid = 3) {
    CanFrame f0{};
    f0.id = makeDroneCanId(16, PM08_BATTERY_INFO_TYPE_ID, node_id);
    f0.length = 8;
    f0.received_at_us = ts_us;
    f0.data[4] = static_cast<uint8_t>(voltage_f16 & 0xFFU);
    f0.data[5] = static_cast<uint8_t>((voltage_f16 >> 8) & 0xFFU);
    f0.data[6] = static_cast<uint8_t>(current_f16 & 0xFFU);
    f0.data[7] = static_cast<uint8_t>(0x80U | (tid & 0x1FU));  // SOT=1, EOT=0, TOG=0

    CanFrame f1{};
    f1.id = makeDroneCanId(16, PM08_BATTERY_INFO_TYPE_ID, node_id);
    f1.length = 8;
    f1.received_at_us = ts_us;
    f1.data[0] = static_cast<uint8_t>((current_f16 >> 8) & 0xFFU);
    f1.data[7] = static_cast<uint8_t>(0x20U | (tid & 0x1FU));  // SOT=0, EOT=0, TOG=1

    TEST_ASSERT_TRUE(can.injectReceivedFrame(f0));
    TEST_ASSERT_TRUE(can.injectReceivedFrame(f1));
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_failsafe_defaults_at_boot() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);

    pm.begin();
    pm.update();

    TEST_ASSERT_TRUE(can.started());
    TEST_ASSERT_FALSE(pm.reading().valid);
    TEST_ASSERT_FALSE(pm.nodeStatus().valid);
    TEST_ASSERT_EQUAL(PowerModuleFault::NodeStatusFault, pm.selfTest());
    TEST_ASSERT_FALSE(pm.isHealthy());
}

void test_circuit_status_and_node_status_decode() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);
    pm.begin();

    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(42, 1234, 0, 0)));
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeCircuitStatusFrame(42, F16_24_0, F16_15_5, 50000)));
    pm.update();

    TEST_ASSERT_TRUE(pm.isHealthy());
    TEST_ASSERT_EQUAL(PowerModuleFault::None, pm.selfTest());

    const PmNodeStatus ns = pm.nodeStatus();
    TEST_ASSERT_TRUE(ns.valid);
    TEST_ASSERT_EQUAL_UINT8(42, ns.node_id);
    TEST_ASSERT_EQUAL_UINT32(1234, ns.uptime_s);
    TEST_ASSERT_EQUAL_UINT8(PM_NODE_HEALTH_OK, ns.health);
    TEST_ASSERT_EQUAL_UINT8(PM_NODE_MODE_OPERATIONAL, ns.mode);

    const PowerReading r = pm.reading();
    TEST_ASSERT_TRUE(r.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 24.0f, r.voltage_v);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.5f, r.current_a);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 372.0f, r.power_w);
    TEST_ASSERT_EQUAL_UINT32(50000, r.timestamp_us);
}

void test_battery_info_multiframe_decode() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);
    pm.begin();

    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(7, 10, 0, 0)));
    injectBatteryInfo(can, 7, F16_25_25, F16_NEG_2_5, 99000);
    pm.update();

    TEST_ASSERT_TRUE(pm.isHealthy());
    const PowerReading r = pm.reading();
    TEST_ASSERT_TRUE(r.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.25f, r.voltage_v);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.5f, r.current_a);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -63.125f, r.power_w);
    TEST_ASSERT_EQUAL_UINT32(99000, r.timestamp_us);
}

void test_data_timeout_marks_reading_invalid() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);
    pm.begin();

    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(42, 1, 0, 0)));
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeCircuitStatusFrame(42, F16_24_0, F16_15_5, 1000)));
    pm.update();
    TEST_ASSERT_TRUE(pm.reading().valid);

    clock.advanceMs(PM_DATA_TIMEOUT_MS + 1);
    pm.update();

    TEST_ASSERT_FALSE(pm.reading().valid);
    TEST_ASSERT_EQUAL(PowerModuleFault::MeasurementMissing, pm.selfTest());
}

void test_node_status_fault_and_timeout() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);
    pm.begin();

    // Non-OK health invalidates reading even when measurements are fresh (TST-01.PM-2, ELE-05).
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(42, 1, 2, 0)));
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeCircuitStatusFrame(42, F16_24_0, F16_15_5, 1000)));
    pm.update();
    TEST_ASSERT_FALSE(pm.reading().valid);
    TEST_ASSERT_EQUAL(PowerModuleFault::NodeStatusFault, pm.selfTest());

    // Recover with healthy NodeStatus, then let NodeStatus time out.
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(42, 2, 0, 0)));
    pm.update();
    TEST_ASSERT_TRUE(pm.isHealthy());

    clock.advanceMs(PM_NODE_STATUS_TIMEOUT_MS + 1);
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeCircuitStatusFrame(42, F16_24_0, F16_15_5, 2000)));
    pm.update();
    TEST_ASSERT_FALSE(pm.nodeStatus().valid);
    TEST_ASSERT_FALSE(pm.reading().valid);
    TEST_ASSERT_EQUAL(PowerModuleFault::NodeStatusFault, pm.selfTest());
}

void test_bus_off_invalidates_everything() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);
    pm.begin();

    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(42, 1, 0, 0)));
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeCircuitStatusFrame(42, F16_24_0, F16_15_5, 1000)));
    pm.update();
    TEST_ASSERT_TRUE(pm.isHealthy());

    can.setBusState(CanBusState::BusOff);
    pm.update();

    TEST_ASSERT_FALSE(pm.reading().valid);
    TEST_ASSERT_FALSE(pm.nodeStatus().valid);
    TEST_ASSERT_EQUAL(PowerModuleFault::CanBusFault, pm.selfTest());
}

void test_nan_measurement_is_rejected() {
    MockCan can;
    MockClock clock;
    PowerModule pm(can, clock);
    pm.begin();

    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeNodeStatusFrame(42, 1, 0, 0)));
    TEST_ASSERT_TRUE(can.injectReceivedFrame(makeCircuitStatusFrame(42, F16_NAN, F16_15_5, 1000)));
    pm.update();

    TEST_ASSERT_FALSE(pm.reading().valid);
    TEST_ASSERT_EQUAL(PowerModuleFault::MeasurementMissing, pm.selfTest());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_failsafe_defaults_at_boot);
    RUN_TEST(test_circuit_status_and_node_status_decode);
    RUN_TEST(test_battery_info_multiframe_decode);
    RUN_TEST(test_data_timeout_marks_reading_invalid);
    RUN_TEST(test_node_status_fault_and_timeout);
    RUN_TEST(test_bus_off_invalidates_everything);
    RUN_TEST(test_nan_measurement_is_rejected);
    return UNITY_END();
}
