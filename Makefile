COMPOSE_FILE := docker/docker-compose.yaml
COMPOSE := docker compose -f $(COMPOSE_FILE)
C ?= firmware

build:
	$(COMPOSE) build

up:
	$(COMPOSE) up -d $(C)

down:
	$(COMPOSE) down

shell:
	docker exec -it $(C) bash

logs:
	$(COMPOSE) logs -f $(C)

# --- Two Teensys on this PC (see firmware/tools/*.py) --------------------------------
# PlatformIO's own Python: it ships pyserial, so nothing else needs installing.
PIO_PYTHON = $(shell pio system info --json-output | python3 -c "import json,sys; print(json.load(sys.stdin)['python_exe']['value'])")
ONLY ?=

.PHONY: flash-both monitor-both link-matrix
ENVS ?=
# Extra build flags for the RF24 test only (firmware/tools/rf24_check/main.cpp), e.g.
#   RF24_TEST="-DRF24_PA=RF24_PA_LOW" make flash-both ENVS=rf24_tx,rf24_rx
RF24_TEST ?=
# env=USB serial number pairs: flash each env on that board, no button needed, e.g.
#   make flash-both BOARDS=tcontrol=20366940,tbench=20365670
BOARDS ?=
flash-both:
	@if [ -n "$(RF24_TEST)" ] && ! echo "$(ONLY)$(ENVS)" | grep -q rf24_; then \
		echo "RF24_TEST only applies to the RF24 test (ENVS=rf24_tx,rf24_rx): the firmware ignores it."; exit 1; fi
	$(if $(RF24_TEST),PLATFORMIO_BUILD_FLAGS="$(RF24_TEST)") "$(PIO_PYTHON)" -I firmware/tools/flash_both.py $(if $(ONLY),--only $(ONLY)) $(if $(ENVS),--envs $(ENVS)) $(if $(BOARDS),--boards $(BOARDS))

monitor-both:
	"$(PIO_PYTHON)" -I firmware/tools/monitor_both.py

# Link quality in both directions at every PA level, plus a noise scan at each board
# (firmware/tools/link_matrix.py). Both boards plugged in; flashes the RF24 test on both.
#   make link-matrix LINK_ARGS="--channels 76,78 --seconds 10"
LINK_ARGS ?=
link-matrix:
	"$(PIO_PYTHON)" -I firmware/tools/link_matrix.py $(LINK_ARGS)
