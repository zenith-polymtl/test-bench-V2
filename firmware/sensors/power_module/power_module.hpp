#pragma once
#include <stdint.h>

#include "hal/can.hpp"
#include "hal/clock.hpp"

namespace sensors {

    constexpr uint32_t PM_DATA_TIMEOUT_MS = 300;          // ELE-05: to confirm.
    constexpr uint32_t PM_NODE_STATUS_TIMEOUT_MS = 2000;  // TST-01.PM-2: to confirm.

    enum class PowerModuleFault : uint8_t {
        None,
        CanBusFault,
        NodeStatusFault,
        MeasurementMissing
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
        
        PmNodeStatus nodeStatus() const { return node_status_; };
        
        void begin();
        void update();
        
        PowerModuleFault selfTest() const;
        PowerReading reading() const { return reading_; }
        bool isHealthy() const;
        
        private:
        hal::ICan& can_;
        hal::IClock& clock_;
        PowerReading reading_{};
        uint32_t last_rx_ms_ = 0;
        bool has_received_ = false;
        uint32_t last_node_status_ms_ = 0;
        bool has_node_status_ = false;
        PmNodeStatus node_status_{};

    };
} // namespace sensors