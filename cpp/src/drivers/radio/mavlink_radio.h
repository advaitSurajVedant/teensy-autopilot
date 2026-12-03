// ELRS receiver (RadioMaster XR1 Nano) in MAVLink mode on a UART.
//
// Incoming: RC_CHANNELS_OVERRIDE (sticks) -> RcSample, RADIO_STATUS -> link
// quality, HEARTBEAT from a ground station -> gcs_seen. Every message is also
// handed to an optional listener (the telemetry service uses this for
// PARAM_* and COMMAND_LONG). Outgoing: send() drops the message (and counts it)
// rather than blocking when the UART buffer is full; the ELRS link is slow.
#pragma once

#include <cstdint>

#include "drivers/byte_stream.h"
#include "drivers/device.h"
#include "drivers/radio/mavlink_include.h"
#include "messages/samples.h"

namespace ap {

struct RadioConfig {
    int32_t baud = 460800;  // ELRS MAVLink default
    int32_t system_id = 1;
    int32_t component_id = 1;  // MAV_COMP_ID_AUTOPILOT1
    int32_t max_bytes_per_poll = 512;
};

class MavlinkListener {
public:
    virtual ~MavlinkListener() = default;
    virtual void on_mavlink(const mavlink_message_t& msg, uint32_t now_ms) = 0;
};

class MavlinkRadio : public Sensor<RcSample> {
public:
    MavlinkRadio(ByteStream& uart, RadioConfig& config) : Sensor("radio"), uart_(uart), config_(config) {}

    void begin(uint32_t now_ms) override;
    void poll(uint32_t now_ms) override;
    void register_params(ParamRegistry& params) override;
    uint32_t stale_after_ms() const override { return 1500; }

    void set_listener(MavlinkListener* listener) { listener_ = listener; }
    bool send(const mavlink_message_t& msg);
    uint8_t system_id() const { return static_cast<uint8_t>(config_.system_id); }
    uint8_t component_id() const { return static_cast<uint8_t>(config_.component_id); }

    RadioStats stats(uint32_t now_ms) const;
    // Time of the last RC frame; 0 if none yet.
    uint32_t last_rc_ms() const { return last_rc_ms_; }
    bool has_rc() const { return last_rc_ms_ != 0; }

    // Exposed for tests: handle one decoded message.
    void handle(const mavlink_message_t& msg, uint32_t now_ms);

private:
    ByteStream& uart_;
    RadioConfig& config_;
    MavlinkListener* listener_ = nullptr;
    mavlink_message_t rx_msg_{};
    mavlink_status_t rx_status_{};
    uint32_t rx_msgs_ = 0, tx_msgs_ = 0, tx_drops_ = 0;
    uint8_t rssi_ = 255, remrssi_ = 255;
    uint32_t gcs_seen_ms_ = 0;
    uint32_t last_rc_ms_ = 0;
};

}  // namespace ap
