#pragma once

#include <stdint.h>

#include "hal/can.hpp"
#include "hal/clock.hpp"

namespace sensors {

constexpr uint32_t PM_DATA_TIMEOUT_MS = 300;          // ELE-05: to confirm (telemetrie.md §2.4).
constexpr uint32_t PM_NODE_STATUS_TIMEOUT_MS = 2000;  // TST-01.PM-2: to confirm.

constexpr uint8_t PM_NODE_HEALTH_OK = 0;         // DroneCAN uavcan.protocol.NodeStatus.HEALTH_OK.
constexpr uint8_t PM_NODE_MODE_OPERATIONAL = 0;  // DroneCAN uavcan.protocol.NodeStatus.MODE_OPERATIONAL.

enum class PowerModuleFault : uint8_t {
    None,
    CanBusFault,         // TST-01.PM-1
    NodeStatusFault,     // TST-01.PM-2
    MeasurementMissing,  // TST-01.PM-3
};

struct PowerReading {
    float voltage_v = 0.0f;
    float current_a = 0.0f;
    float power_w = 0.0f;
    uint32_t timestamp_us = 0;
    bool valid = false;
};

struct PmNodeStatus {
    uint8_t node_id = 0;
    uint8_t health = 0;
    uint8_t mode = 0;
    uint32_t uptime_s = 0;
    bool valid = false;
};

class PowerModule {
public:
    PowerModule(hal::ICan& can, hal::IClock& clock);

    void begin();
    void update();

    PowerModuleFault selfTest() const;
    PowerReading reading() const { return reading_; }
    PmNodeStatus nodeStatus() const { return node_status_; }
    bool isHealthy() const;

private:
    struct BatteryInfoTransfer {
        uint8_t node_id = 0;
        uint8_t transfer_id = 0;
        uint16_t voltage_raw = 0;
        uint8_t current_lo = 0;
        bool in_progress = false;
    };

    void handleFrame(const hal::CanFrame& frame, uint32_t now_ms);
    void handleNodeStatus(const hal::CanFrame& frame, uint8_t node_id, uint32_t now_ms);
    void handleCircuitStatus(const hal::CanFrame& frame, uint32_t now_ms);
    void handleBatteryInfo(const hal::CanFrame& frame, uint8_t node_id, uint32_t now_ms);
    void storeMeasurement(float voltage_v, float current_a, uint32_t timestamp_us, uint32_t now_ms);

    hal::ICan& can_;
    hal::IClock& clock_;
    PowerReading reading_{};
    PmNodeStatus node_status_{};
    BatteryInfoTransfer battery_rx_{};
    uint32_t last_rx_ms_ = 0;
    uint32_t last_node_status_ms_ = 0;
    bool has_received_ = false;
    bool has_node_status_ = false;
};

}  // namespace sensors
