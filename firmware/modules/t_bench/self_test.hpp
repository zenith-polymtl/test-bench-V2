// TODO: create a real self test impl once peripherals are impld
#pragma once
#include <stdint.h>

namespace t_bench {

  struct SelfTestResult {
      bool passed;
      uint16_t fail_mask;  // protocol::selftest_fail::* (messages.md 2.4)
      uint8_t cells;       // configured battery cell count, for HskResp
      uint16_t voltage;    // battery voltage in 0.01 V, for HskResp
  };

  class ISelfTest {
  public:
      virtual ~ISelfTest() = default;
      virtual void start() = 0;
      virtual bool poll(SelfTestResult& result) = 0;
  };

  // TEMPORARY
  class StubSelfTest : public ISelfTest {
  public:
      void start() override {}
      bool poll(SelfTestResult& result) override {
          result = {true, 0, STUB_CELLS, STUB_VOLTAGE_10MV};
          return true;
      }

  private:
      static constexpr uint8_t STUB_CELLS = 0;          // à confirmer: configured cell count
      static constexpr uint16_t STUB_VOLTAGE_10MV = 0;  // à confirmer: no battery measurement yet
  };
}
