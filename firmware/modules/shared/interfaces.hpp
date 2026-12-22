#pragma once
#include <stdint.h>

enum class HandshakeState : uint8_t { 
  Idle, 
  Sending, 
  Done, 
  Failed 
};
