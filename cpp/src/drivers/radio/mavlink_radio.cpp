#include "drivers/radio/mavlink_radio.h"

#include "core/time.h"

namespace ap {

namespace {
constexpr uint32_t kGcsTimeoutMs = 3000;

bool plausible_stick(uint16_t us) { return us >= 800 && us <= 2200; }
}  // namespace

void MavlinkRadio::register_params(ParamRegistry& params) {
    params.add_int("radio.baud", &config_.baud, 9600, 2000000, "UART baud", kParamRestartDevice);
    params.add_int("radio.sysid", &config_.system_id, 1, 254, "our MAVLink system id", kParamReboot);
}

void MavlinkRadio::begin(uint32_t now_ms) {
    health_.starting(now_ms);
    uart_.begin(static_cast<uint32_t>(config_.baud));
}

void MavlinkRadio::poll(uint32_t now_ms) {
    for (int n = 0; n < config_.max_bytes_per_poll && uart_.available() > 0; ++n) {
        const int c = uart_.read();
        if (c < 0) break;
        if (mavlink_parse_char(MAVLINK_COMM_0, static_cast<uint8_t>(c), &rx_msg_, &rx_status_)) {
            handle(rx_msg_, now_ms);
        }
    }
}

void MavlinkRadio::handle(const mavlink_message_t& msg, uint32_t now_ms) {
    ++rx_msgs_;
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
            if (mavlink_msg_heartbeat_get_type(&msg) == MAV_TYPE_GCS) gcs_seen_ms_ = now_ms;
            break;

        case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE: {
            // ELRS fills in the target ids itself, so we accept any target here.
            mavlink_rc_channels_override_t rc;
            mavlink_msg_rc_channels_override_decode(&msg, &rc);
            const uint16_t raw[RcSample::kChannels] = {rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw,
                                                       rc.chan5_raw, rc.chan6_raw, rc.chan7_raw, rc.chan8_raw};
            // The four primary sticks must be real values (0/65535 mean "ignore").
            bool ok = true;
            for (int i = 0; i < 4; ++i) ok = ok && plausible_stick(raw[i]);
            if (!ok) {
                health_.error(now_ms, 50);
                break;
            }
            RcSample s;
            s.t_ms = now_ms;
            for (int i = 0; i < RcSample::kChannels; ++i) {
                s.ch[i] = plausible_stick(raw[i]) ? raw[i] : latest().ch[i];
            }
            last_rc_ms_ = now_ms;
            publish(s);
            break;
        }

        case MAVLINK_MSG_ID_RADIO_STATUS:
            rssi_ = mavlink_msg_radio_status_get_rssi(&msg);
            remrssi_ = mavlink_msg_radio_status_get_remrssi(&msg);
            health_.sample_ok(now_ms);  // the receiver is alive even without sticks
            break;

        default:
            break;
    }
    if (listener_ != nullptr) listener_->on_mavlink(msg, now_ms);
}

bool MavlinkRadio::send(const mavlink_message_t& msg) {
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buffer, &msg);
    if (uart_.write_space() < len) {
        ++tx_drops_;
        return false;
    }
    uart_.write(buffer, len);
    ++tx_msgs_;
    return true;
}

RadioStats MavlinkRadio::stats(uint32_t now_ms) const {
    RadioStats s;
    s.t_ms = now_ms;
    s.rx_msgs = rx_msgs_;
    s.rx_drops = rx_status_.packet_rx_drop_count;
    s.tx_msgs = tx_msgs_;
    s.tx_drops = tx_drops_;
    s.rssi = rssi_;
    s.remrssi = remrssi_;
    s.gcs_seen = (gcs_seen_ms_ != 0 && elapsed(now_ms, gcs_seen_ms_) < kGcsTimeoutMs) ? 1 : 0;
    return s;
}

}  // namespace ap
