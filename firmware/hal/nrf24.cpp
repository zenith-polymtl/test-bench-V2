#include "hal/nrf24.hpp"

#include <string.h>

#include "hal/nrf24_registers.hpp"

namespace nrf24 {

namespace {
constexpr uint8_t PIPE_BIT = 1u << PIPE;
// Dynamic payload length (our messages are 6 to 24 bytes) and replies in the ack.
constexpr uint8_t FEATURES = bits::EN_DPL | bits::EN_ACK_PAY;
constexpr uint8_t ADDRESS_WIDTH_VALUE = ADDRESS_BYTES - 2;  // SETUP_AW encoding
}  // namespace

// ---------------------------------------------------------------------------
// Initialisation
// ---------------------------------------------------------------------------

bool Device::begin() {
    state_ = State::Off;
    onBegin();
    if (!isValidConfig(config_)) return false;
    // CE low (standby) before touching any register.
    if (!gpio_.configureOutput(ce_pin_, hal::GpioLevel::Low)) return false;

    // Registers are written powered down. A refused or ignored write is caught by the
    // read-back below, so the individual results are not checked.
    writeRegister(reg::CONFIG, configValue() & static_cast<uint8_t>(~bits::PWR_UP));
    writeRegister(reg::SETUP_AW, ADDRESS_WIDTH_VALUE);
    writeRegister(reg::SETUP_RETR, retryValue());
    writeRegister(reg::RF_CH, config_.channel);
    writeRegister(reg::RF_SETUP, rfSetupValue());
    writeRegister(reg::EN_AA, PIPE_BIT);
    writeRegister(reg::EN_RXADDR, PIPE_BIT);
    // The transmitter receives the hardware ack on pipe 0, so TX_ADDR and RX_ADDR_P0 match.
    writeAddress(reg::RX_ADDR_P0);
    writeAddress(reg::TX_ADDR);

    writeRegister(reg::FEATURE, FEATURES);
    uint8_t feature = 0;
    if (!readRegister(reg::FEATURE, feature)) return false;
    if (feature != FEATURES) {
        // Non-plus chips ignore FEATURE and DYNPD until ACTIVATE. Sent only when needed
        // because it toggles: sending it to an already unlocked chip would lock it again.
        const uint8_t activate[2] = {cmd::ACTIVATE, cmd::ACTIVATE_KEY};
        spi_.transfer(activate, nullptr, sizeof(activate));
        writeRegister(reg::FEATURE, FEATURES);
    }
    writeRegister(reg::DYNPD, PIPE_BIT);

    command(cmd::FLUSH_TX);
    command(cmd::FLUSH_RX);
    writeRegister(reg::STATUS, bits::ST_IRQ_FLAGS);
    writeRegister(reg::CONFIG, configValue());  // sets PWR_UP

    if (!verifyChip()) return false;
    power_up_start_us_ = clock_.nowUs();
    state_ = State::PoweringUp;
    return true;
}

void Device::poll() {
    if (state_ != State::PoweringUp) return;
    if (clock_.nowUs() - power_up_start_us_ < POWER_UP_DELAY_US) return;
    // CE stays high from now on. Receiver: it listens. Transmitter: it idles with an empty
    // TX FIFO and sends as soon as a payload is written (not verified on hardware).
    // Rejected: a 10 us CE pulse per packet (needs a busy-wait).
    if (gpio_.write(ce_pin_, hal::GpioLevel::High)) state_ = State::Ready;
}

bool Device::verifyChip() {
    struct Expected {
        uint8_t address;
        uint8_t value;
        uint8_t mask;
    };
    const Expected expected[] = {
        {reg::CONFIG, configValue(), 0xFF},
        {reg::EN_AA, PIPE_BIT, 0xFF},
        {reg::EN_RXADDR, PIPE_BIT, 0xFF},
        {reg::SETUP_AW, ADDRESS_WIDTH_VALUE, 0xFF},
        {reg::SETUP_RETR, retryValue(), 0xFF},
        {reg::RF_CH, config_.channel, 0xFF},
        // Bit 0 is "don't care" on the plus chip: it may not read back as written.
        {reg::RF_SETUP, rfSetupValue(), static_cast<uint8_t>(~bits::RF_LNA_HCURR)},
        {reg::DYNPD, PIPE_BIT, 0xFF},
        {reg::FEATURE, FEATURES, 0xFF},
    };
    for (const Expected& e : expected) {
        uint8_t value = 0;
        if (!readRegister(e.address, value)) return false;
        if ((value & e.mask) != (e.value & e.mask)) return false;
    }
    return addressMatches(reg::RX_ADDR_P0) && addressMatches(reg::TX_ADDR);
}

bool Device::readDebugSnapshot(DebugSnapshot& out) {
    return readRegister(reg::CONFIG, out.config) && readRegister(reg::RF_CH, out.rf_ch) &&
           readRegister(reg::RF_SETUP, out.rf_setup) && readRegister(reg::STATUS, out.status) &&
           readRegister(reg::FIFO_STATUS, out.fifo_status) &&
           readRegister(reg::OBSERVE_TX, out.observe_tx) && readRegister(reg::RPD, out.rpd) &&
           readRegister(reg::EN_AA, out.en_aa) && readRegister(reg::FEATURE, out.feature) &&
           readRegister(reg::DYNPD, out.dynpd);
}

uint8_t Device::configValue() const {
    // 2-byte CRC (TX-03). IRQ sources are left enabled but the IRQ pin is not wired in.
    uint8_t value = bits::EN_CRC | bits::CRC_2_BYTES | bits::PWR_UP;
    if (role_ == Role::Receiver) value |= bits::PRIM_RX;
    return value;
}

uint8_t Device::rfSetupValue() const {
    uint8_t value = bits::RF_LNA_HCURR;
    value |= static_cast<uint8_t>(static_cast<uint8_t>(config_.pa_level) << bits::RF_PWR_SHIFT);
    if (config_.data_rate == DataRate::Kbps250) value |= bits::RF_DR_LOW;
    if (config_.data_rate == DataRate::Mbps2) value |= bits::RF_DR_HIGH;
    return value;
}

uint8_t Device::retryValue() const {
    return static_cast<uint8_t>((config_.retry_delay_steps << bits::ARD_SHIFT) |
                                config_.retry_count);
}

// ---------------------------------------------------------------------------
// SPI access: one call = one chip-select frame
// ---------------------------------------------------------------------------

bool Device::readStatus(uint8_t& status) {
    const uint8_t tx = cmd::NOP;
    uint8_t rx = 0;
    if (!spi_.transfer(&tx, &rx, 1)) return false;
    if ((rx & bits::ST_RESERVED) != 0) return false;
    status = rx;
    return true;
}

bool Device::command(uint8_t command_byte) {
    return spi_.transfer(&command_byte, nullptr, 1);
}

bool Device::writeRegister(uint8_t address, uint8_t value) {
    const uint8_t tx[2] = {
        static_cast<uint8_t>(cmd::W_REGISTER | (address & cmd::REGISTER_MASK)), value};
    return spi_.transfer(tx, nullptr, sizeof(tx));
}

bool Device::readRegister(uint8_t address, uint8_t& value) {
    const uint8_t tx[2] = {
        static_cast<uint8_t>(cmd::R_REGISTER | (address & cmd::REGISTER_MASK)), 0};
    uint8_t rx[2] = {};
    if (!spi_.transfer(tx, rx, sizeof(tx))) return false;
    value = rx[1];  // rx[0] is STATUS
    return true;
}

bool Device::writeAddress(uint8_t address_register) {
    uint8_t tx[1 + ADDRESS_BYTES];
    tx[0] = static_cast<uint8_t>(cmd::W_REGISTER | address_register);
    memcpy(&tx[1], config_.address, ADDRESS_BYTES);
    return spi_.transfer(tx, nullptr, sizeof(tx));
}

bool Device::addressMatches(uint8_t address_register) {
    uint8_t tx[1 + ADDRESS_BYTES] = {
        static_cast<uint8_t>(cmd::R_REGISTER | address_register)};
    uint8_t rx[1 + ADDRESS_BYTES] = {};
    if (!spi_.transfer(tx, rx, sizeof(tx))) return false;
    return memcmp(&rx[1], config_.address, ADDRESS_BYTES) == 0;
}

bool Device::writePayload(uint8_t command_byte, const void* data, size_t len) {
    if (data == nullptr || len == 0 || len > PAYLOAD_MAX_BYTES) return false;
    uint8_t tx[1 + PAYLOAD_MAX_BYTES];
    tx[0] = command_byte;
    memcpy(&tx[1], data, len);
    return spi_.transfer(tx, nullptr, 1 + len);
}

bool Device::readFrame(Frame& frame) {
    uint8_t status = 0;
    if (!readStatus(status)) return false;
    const uint8_t pipe = (status >> bits::ST_RX_P_NO_SHIFT) & bits::ST_RX_P_NO_MASK;
    if (pipe != PIPE) return false;  // RX_P_NO_EMPTY (only pipe 0 is enabled)

    const uint8_t width_tx[2] = {cmd::R_RX_PL_WID, 0};
    uint8_t width_rx[2] = {};
    if (!spi_.transfer(width_tx, width_rx, sizeof(width_tx))) return false;
    const uint8_t width = width_rx[1];
    if (width == 0 || width > PAYLOAD_MAX_BYTES) {
        // Corrupt: the datasheet requires a flush (RF24 does the same, plus a delay(2) we
        // must not copy). This also drops any payload queued behind it.
        command(cmd::FLUSH_RX);
        writeRegister(reg::STATUS, bits::ST_RX_DR);
        return false;
    }

    uint8_t tx[1 + PAYLOAD_MAX_BYTES] = {cmd::R_RX_PAYLOAD};
    uint8_t rx[1 + PAYLOAD_MAX_BYTES] = {};
    if (!spi_.transfer(tx, rx, 1u + width)) return false;
    memcpy(frame.data, &rx[1], width);
    frame.len = width;
    writeRegister(reg::STATUS, bits::ST_RX_DR);
    return true;
}

// ---------------------------------------------------------------------------
// Receiver (sensor Teensy)
// ---------------------------------------------------------------------------

void Receiver::onBegin() {
    ack_allowed_ = true;  // begin() flushes the TX FIFO: nothing is queued anymore
}

size_t Receiver::receive(Frame (&frames)[FIFO_DEPTH]) {
    if (!isReady()) return 0;
    // Bounded by the array: a packet arriving while draining is read on the next loop.
    size_t count = 0;
    while (count < FIFO_DEPTH && readFrame(frames[count])) count++;
    if (count > 0) ack_allowed_ = true;
    return count;
}

bool Receiver::queueAckPayload(const void* data, size_t len) {
    if (!isReady() || !ack_allowed_) return false;
    uint8_t status = 0;
    if (!readStatus(status) || (status & bits::ST_TX_FULL) != 0) return false;
    if (!writePayload(cmd::W_ACK_PAYLOAD | PIPE, data, len)) return false;
    ack_allowed_ = false;
    return true;
}

// ---------------------------------------------------------------------------
// Transmitter (control Teensy)
// ---------------------------------------------------------------------------

void Transmitter::onBegin() {
    pending_ = false;
}

bool Transmitter::send(const void* data, size_t len) {
    if (!isReady() || pending_) return false;
    if (!writePayload(cmd::W_TX_PAYLOAD, data, len)) return false;
    pending_ = true;
    send_start_us_ = clock().nowUs();
    return true;
}

TxResult Transmitter::update(Frame& ack, bool& has_ack) {
    has_ack = false;
    if (!pending_) return TxResult::Idle;

    uint8_t status = 0;
    if (readStatus(status)) {
        if ((status & bits::ST_MAX_RT) != 0) {
            abortSend();
            return TxResult::Failed;
        }
        if ((status & bits::ST_TX_DS) != 0) {
            writeRegister(reg::STATUS, bits::ST_TX_DS);
            pending_ = false;
            // Keep the newest reply: older telemetry is obsolete.
            Frame frame;
            for (size_t i = 0; i < FIFO_DEPTH && readFrame(frame); i++) {
                ack = frame;
                has_ack = true;
            }
            return TxResult::Delivered;
        }
    }
    if (clock().nowUs() - send_start_us_ >= TX_TIMEOUT_US) {
        abortSend();
        return TxResult::Failed;
    }
    return TxResult::Pending;
}

void Transmitter::abortSend() {
    // ORDER MATTERS: flush first. CE is high, so clearing MAX_RT while the packet is still
    // in the TX FIFO would send it again (TX-05, TX-06).
    command(cmd::FLUSH_TX);
    writeRegister(reg::STATUS, bits::ST_MAX_RT | bits::ST_TX_DS);
    pending_ = false;
}

}  // namespace nrf24
