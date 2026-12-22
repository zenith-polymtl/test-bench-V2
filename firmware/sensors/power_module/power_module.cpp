#include "sensors/power_module/power_module.hpp"

#include <cmath>

namespace sensors {

namespace {

constexpr uint8_t TAIL_SOT_MASK = 0x80U;
constexpr uint8_t TAIL_EOT_MASK = 0x40U;
constexpr uint8_t TAIL_TOG_MASK = 0x20U;
constexpr uint8_t TAIL_TID_MASK = 0x1FU;
constexpr uint8_t TAIL_SINGLE_FRAME = TAIL_SOT_MASK | TAIL_EOT_MASK;

uint16_t extractTypeId(uint32_t can_id) {
    return static_cast<uint16_t>((can_id >> 8) & 0xFFFFU);
}

uint8_t extractNodeId(uint32_t can_id) {
    return static_cast<uint8_t>(can_id & 0x7FU);
}

bool isServiceFrame(uint32_t can_id) {
    return (can_id & 0x80U) != 0U;
}

uint16_t readU16Le(const uint8_t* data) {
    return static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t readU32Le(const uint8_t* data) {
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

float decodeFloat16(uint16_t raw) {
    const bool negative = (raw & 0x8000U) != 0U;
    const uint16_t exp = (raw >> 10) & 0x1FU;
    const uint16_t mant = raw & 0x03FFU;

    float value = 0.0f;
    if (exp == 0x1FU) {
        value = (mant == 0U) ? INFINITY : NAN;
    } else if (exp == 0U) {
        value = (mant == 0U) ? 0.0f : std::ldexp(static_cast<float>(mant), -24);
    } else {
        value = std::ldexp(static_cast<float>(mant | 0x0400U), static_cast<int>(exp) - 25);
    }
    return negative ? -value : value;
}

hal::CanFilter makeMessageFilter(uint16_t type_id) {
    return hal::CanFilter{
        static_cast<uint32_t>(type_id) << 8,
        hal::DRONECAN_MESSAGE_TYPE_MASK,
    };
}

}  // namespace

PowerModule::PowerModule(hal::ICan& can, hal::IClock& clock)
    : can_(can), clock_(clock) {}

void PowerModule::begin() {
    can_.addFilter(makeMessageFilter(hal::PM08_NODE_STATUS_TYPE_ID));
    can_.addFilter(makeMessageFilter(hal::PM08_CIRCUIT_STATUS_TYPE_ID));
    can_.addFilter(makeMessageFilter(hal::PM08_BATTERY_INFO_TYPE_ID));
    can_.begin();
}

void PowerModule::update() {
    const uint32_t now_ms = clock_.nowMs();

    hal::CanFrame frame{};
    while (can_.receive(frame)) {
        handleFrame(frame, now_ms);
    }

    const bool bus_off = (can_.busState() == hal::CanBusState::BusOff);
    const bool node_status_fresh =
        has_node_status_ && ((now_ms - last_node_status_ms_) <= PM_NODE_STATUS_TIMEOUT_MS);
    const bool data_fresh =
        has_received_ && ((now_ms - last_rx_ms_) <= PM_DATA_TIMEOUT_MS);

    node_status_.valid = !bus_off && node_status_fresh;  // TST-01.PM-2, ELE-05
    const bool node_ok = node_status_.valid &&
                         (node_status_.health == PM_NODE_HEALTH_OK) &&
                         (node_status_.mode == PM_NODE_MODE_OPERATIONAL);
    reading_.valid = !bus_off && node_ok && data_fresh;  // ELE-05, SUR-04
}

PowerModuleFault PowerModule::selfTest() const {
    if (can_.busState() == hal::CanBusState::BusOff) {
        return PowerModuleFault::CanBusFault;  // TST-01.PM-1
    }
    if (!node_status_.valid ||
        node_status_.health != PM_NODE_HEALTH_OK ||
        node_status_.mode != PM_NODE_MODE_OPERATIONAL) {
        return PowerModuleFault::NodeStatusFault;  // TST-01.PM-2
    }
    if (!reading_.valid) {
        return PowerModuleFault::MeasurementMissing;  // TST-01.PM-3
    }
    return PowerModuleFault::None;
}

bool PowerModule::isHealthy() const {
    return selfTest() == PowerModuleFault::None;
}

void PowerModule::handleFrame(const hal::CanFrame& frame, uint32_t now_ms) {
    if (frame.length == 0 || isServiceFrame(frame.id)) return;

    const uint16_t type_id = extractTypeId(frame.id);
    const uint8_t node_id = extractNodeId(frame.id);

    if (type_id == hal::PM08_NODE_STATUS_TYPE_ID) {
        handleNodeStatus(frame, node_id, now_ms);
    } else if (type_id == hal::PM08_CIRCUIT_STATUS_TYPE_ID) {
        handleCircuitStatus(frame, now_ms);
    } else if (type_id == hal::PM08_BATTERY_INFO_TYPE_ID) {
        handleBatteryInfo(frame, node_id, now_ms);
    }
}

void PowerModule::handleNodeStatus(const hal::CanFrame& frame, uint8_t node_id, uint32_t now_ms) {
    // uavcan.protocol.NodeStatus: 7-byte payload + 1 tail byte (single frame).
    if (frame.length != 8) return;
    const uint8_t tail = frame.data[7];
    if ((tail & TAIL_SINGLE_FRAME) != TAIL_SINGLE_FRAME) return;

    node_status_.node_id = node_id;
    node_status_.uptime_s = readU32Le(&frame.data[0]);
    node_status_.health = static_cast<uint8_t>((frame.data[4] >> 6) & 0x03U);
    node_status_.mode = static_cast<uint8_t>((frame.data[4] >> 3) & 0x07U);
    last_node_status_ms_ = now_ms;
    has_node_status_ = true;
}

void PowerModule::handleCircuitStatus(const hal::CanFrame& frame, uint32_t now_ms) {
    // uavcan.equipment.power.CircuitStatus: [circuit_id:2][voltage:f16][current:f16][err:1][tail:1].
    if (frame.length != 8) return;
    const uint8_t tail = frame.data[7];
    if ((tail & TAIL_SINGLE_FRAME) != TAIL_SINGLE_FRAME) return;

    const float voltage_v = decodeFloat16(readU16Le(&frame.data[2]));
    const float current_a = decodeFloat16(readU16Le(&frame.data[4]));
    storeMeasurement(voltage_v, current_a, frame.received_at_us, now_ms);
}

void PowerModule::handleBatteryInfo(const hal::CanFrame& frame, uint8_t node_id, uint32_t now_ms) {
    // uavcan.equipment.power.BatteryInfo is a multi-frame DroneCAN transfer:
    //   Frame 0 (SOT=1, EOT=0, TOG=0): [crc:2][temp:f16][voltage:f16][current_lo:1][tail:1]
    //   Frame 1 (SOT=0, TOG=1):        [current_hi:1][...][tail:1]
    if (frame.length < 2) return;
    const uint8_t tail = frame.data[frame.length - 1];
    const bool sot = (tail & TAIL_SOT_MASK) != 0U;
    const bool eot = (tail & TAIL_EOT_MASK) != 0U;
    const bool tog = (tail & TAIL_TOG_MASK) != 0U;
    const uint8_t tid = tail & TAIL_TID_MASK;

    if (sot && !eot && !tog && frame.length == 8) {
        battery_rx_.node_id = node_id;
        battery_rx_.transfer_id = tid;
        battery_rx_.voltage_raw = readU16Le(&frame.data[4]);
        battery_rx_.current_lo = frame.data[6];
        battery_rx_.in_progress = true;
        return;
    }

    if (battery_rx_.in_progress && !sot && tog &&
        node_id == battery_rx_.node_id && tid == battery_rx_.transfer_id) {
        const uint16_t current_raw =
            static_cast<uint16_t>(battery_rx_.current_lo) |
            (static_cast<uint16_t>(frame.data[0]) << 8);
        battery_rx_.in_progress = false;

        const float voltage_v = decodeFloat16(battery_rx_.voltage_raw);
        const float current_a = decodeFloat16(current_raw);
        storeMeasurement(voltage_v, current_a, frame.received_at_us, now_ms);
    }
}

void PowerModule::storeMeasurement(
    float voltage_v, float current_a, uint32_t timestamp_us, uint32_t now_ms) {
    if (!std::isfinite(voltage_v) || !std::isfinite(current_a)) return;  // SUR-04

    reading_.voltage_v = voltage_v;
    reading_.current_a = current_a;
    reading_.power_w = voltage_v * current_a;
    reading_.timestamp_us = timestamp_us;
    last_rx_ms_ = now_ms;
    has_received_ = true;
}

}  // namespace sensors
