#include "t_bench.hpp"

t_bench::Tbench bench;

void setup() {
  bench.setup();
}

void loop() {
  bench.poll();
}
