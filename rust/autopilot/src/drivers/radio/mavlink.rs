//! Minimal MAVLink v2 codec for the messages V0 uses (common dialect).
//!
//! Wire format and CRC_EXTRA values come from the official C library
//! (mavlink/c_library_v2, the commit pinned in cpp/platformio.ini). The tests
//! compare our bytes with bytes produced by that library (tests.rs, golden_frames.inc).

pub const STX_V2: u8 = 0xFD;
pub const STX_V1: u8 = 0xFE;
pub const MAX_PAYLOAD: usize = 255;
pub const MAX_FRAME: usize = 12 + MAX_PAYLOAD;

pub mod id {
    pub const HEARTBEAT: u32 = 0;
    pub const SYS_STATUS: u32 = 1;
    pub const PARAM_REQUEST_READ: u32 = 20;
    pub const PARAM_REQUEST_LIST: u32 = 21;
    pub const PARAM_VALUE: u32 = 22;
    pub const PARAM_SET: u32 = 23;
    pub const GPS_RAW_INT: u32 = 24;
    pub const ATTITUDE: u32 = 30;
    pub const GLOBAL_POSITION_INT: u32 = 33;
    pub const RC_CHANNELS_OVERRIDE: u32 = 70;
    pub const VFR_HUD: u32 = 74;
    pub const COMMAND_LONG: u32 = 76;
    pub const COMMAND_ACK: u32 = 77;
    pub const RADIO_STATUS: u32 = 109;
}

/// (CRC_EXTRA, full payload length) per message id.
pub fn message_info(msgid: u32) -> Option<(u8, usize)> {
    Some(match msgid {
        id::HEARTBEAT => (50, 9),
        id::SYS_STATUS => (124, 43),
        id::PARAM_REQUEST_READ => (214, 20),
        id::PARAM_REQUEST_LIST => (159, 2),
        id::PARAM_VALUE => (220, 25),
        id::PARAM_SET => (168, 23),
        id::GPS_RAW_INT => (24, 52),
        id::ATTITUDE => (39, 28),
        id::GLOBAL_POSITION_INT => (104, 28),
        id::RC_CHANNELS_OVERRIDE => (124, 38),
        id::VFR_HUD => (20, 20),
        id::COMMAND_LONG => (152, 33),
        id::COMMAND_ACK => (143, 10),
        id::RADIO_STATUS => (185, 9),
        _ => return None,
    })
}

// Constants used by V0 (values from the MAVLink common dialect).
pub const MAV_TYPE_FIXED_WING: u8 = 1;
pub const MAV_TYPE_GCS: u8 = 6;
pub const MAV_AUTOPILOT_GENERIC: u8 = 0;
pub const MAV_MODE_FLAG_SAFETY_ARMED: u8 = 128;
pub const MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: u8 = 1;
pub const MAV_STATE_STANDBY: u8 = 3;
pub const MAV_STATE_ACTIVE: u8 = 4;
pub const MAV_PARAM_TYPE_INT32: u8 = 6;
pub const MAV_PARAM_TYPE_REAL32: u8 = 9;
pub const MAV_CMD_COMPONENT_ARM_DISARM: u16 = 400;
pub const MAV_RESULT_ACCEPTED: u8 = 0;
pub const MAV_RESULT_UNSUPPORTED: u8 = 3;
pub const GPS_FIX_TYPE_NO_FIX: u8 = 1;
pub const GPS_FIX_TYPE_3D_FIX: u8 = 3;
pub const SENSOR_3D_GYRO: u32 = 1;
pub const SENSOR_ABSOLUTE_PRESSURE: u32 = 8;
pub const SENSOR_DIFFERENTIAL_PRESSURE: u32 = 16;
pub const SENSOR_GPS: u32 = 32;
pub const SENSOR_RC_RECEIVER: u32 = 65536;

/// X.25 / MCRF4XX CRC as used by MAVLink.
pub fn crc_accumulate(byte: u8, crc: u16) -> u16 {
    let mut tmp = byte ^ (crc & 0xFF) as u8;
    tmp ^= tmp << 4;
    (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4)
}

fn crc_of(bytes: &[u8], extra: u8) -> u16 {
    let mut crc = 0xFFFF;
    for &b in bytes {
        crc = crc_accumulate(b, crc);
    }
    crc_accumulate(extra, crc)
}

/// A received message: header fields and the payload zero-extended to full length.
#[derive(Clone)]
pub struct Frame {
    pub msgid: u32,
    pub sysid: u8,
    pub compid: u8,
    pub payload: [u8; MAX_PAYLOAD],
}

/// Encodes one v2 frame (payload trailing zeros trimmed, as the spec requires).
/// Returns the frame length, or 0 for an unknown message.
pub fn encode(
    seq: u8,
    sysid: u8,
    compid: u8,
    msgid: u32,
    payload: &[u8],
    out: &mut [u8; MAX_FRAME],
) -> usize {
    let Some((extra, full)) = message_info(msgid) else {
        return 0;
    };
    let mut len = payload.len().min(full);
    while len > 1 && payload[len - 1] == 0 {
        len -= 1;
    }
    out[0] = STX_V2;
    out[1] = len as u8;
    out[2] = 0; // incompat flags
    out[3] = 0; // compat flags
    out[4] = seq;
    out[5] = sysid;
    out[6] = compid;
    out[7..10].copy_from_slice(&msgid.to_le_bytes()[..3]);
    out[10..10 + len].copy_from_slice(&payload[..len]);
    let crc = crc_of(&out[1..10 + len], extra);
    out[10 + len..12 + len].copy_from_slice(&crc.to_le_bytes());
    12 + len
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ParseState {
    Idle,
    Header,
    Body,
}

/// Byte-at-a-time parser for v1 and v2 frames. Frames for messages we don't
/// know (no CRC_EXTRA) are counted and skipped.
pub struct Parser {
    state: ParseState,
    buf: [u8; MAX_FRAME + 13],
    have: usize,
    need: usize,
    v2: bool,
    pub crc_errors: u32,
    pub unknown: u32,
}

impl Default for Parser {
    fn default() -> Self {
        Self {
            state: ParseState::Idle,
            buf: [0; MAX_FRAME + 13],
            have: 0,
            need: 0,
            v2: true,
            crc_errors: 0,
            unknown: 0,
        }
    }
}

impl Parser {
    pub fn feed(&mut self, b: u8) -> Option<Frame> {
        match self.state {
            ParseState::Idle => {
                if b == STX_V2 || b == STX_V1 {
                    self.v2 = b == STX_V2;
                    self.buf[0] = b;
                    self.have = 1;
                    self.need = if self.v2 { 10 } else { 6 };
                    self.state = ParseState::Header;
                }
                None
            }
            ParseState::Header => {
                self.buf[self.have] = b;
                self.have += 1;
                if self.have == self.need {
                    let len = self.buf[1] as usize;
                    if self.v2 && self.buf[2] & !0x01 != 0 {
                        self.state = ParseState::Idle; // incompatible flags we don't support
                        return None;
                    }
                    let signature = if self.v2 && self.buf[2] & 0x01 != 0 {
                        13
                    } else {
                        0
                    };
                    self.need = self.have + len + 2 + signature;
                    self.state = ParseState::Body;
                }
                None
            }
            ParseState::Body => {
                self.buf[self.have] = b;
                self.have += 1;
                if self.have < self.need {
                    return None;
                }
                self.state = ParseState::Idle;
                self.finish()
            }
        }
    }

    fn finish(&mut self) -> Option<Frame> {
        // No signing key/replay verifier is implemented. Consume signed frames
        // completely, but never deliver unverified commands to the application.
        if self.v2 && self.buf[2] & 1 != 0 {
            self.unknown += 1;
            return None;
        }
        let len = self.buf[1] as usize;
        let (header, msgid, sysid, compid) = if self.v2 {
            let id = u32::from_le_bytes([self.buf[7], self.buf[8], self.buf[9], 0]);
            (10, id, self.buf[5], self.buf[6])
        } else {
            (6, self.buf[5] as u32, self.buf[3], self.buf[4])
        };
        let Some((extra, full)) = message_info(msgid) else {
            self.unknown += 1;
            return None;
        };
        let crc = crc_of(&self.buf[1..header + len], extra);
        let got = u16::from_le_bytes([self.buf[header + len], self.buf[header + len + 1]]);
        if crc != got {
            self.crc_errors += 1;
            return None;
        }
        let mut payload = [0u8; MAX_PAYLOAD];
        let n = len.min(full);
        payload[..n].copy_from_slice(&self.buf[header..header + n]);
        Some(Frame {
            msgid,
            sysid,
            compid,
            payload,
        })
    }
}

// ---------------------------------------------------------------- payload helpers

/// Little-endian payload writer.
pub struct Writer {
    pub buf: [u8; MAX_PAYLOAD],
    pub len: usize,
}
impl Default for Writer {
    fn default() -> Self {
        Self {
            buf: [0; MAX_PAYLOAD],
            len: 0,
        }
    }
}
impl Writer {
    pub fn bytes(&mut self, b: &[u8]) -> &mut Self {
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        self
    }
    pub fn u8(&mut self, v: u8) -> &mut Self {
        self.bytes(&[v])
    }
    pub fn i8(&mut self, v: i8) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    pub fn u16(&mut self, v: u16) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    pub fn i16(&mut self, v: i16) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    pub fn u32(&mut self, v: u32) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    pub fn i32(&mut self, v: i32) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    pub fn u64(&mut self, v: u64) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    pub fn f32(&mut self, v: f32) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Fixed-size, zero-padded string (param ids are 16 bytes).
    pub fn text(&mut self, s: &str, size: usize) -> &mut Self {
        let n = s.len().min(size);
        self.bytes(&s.as_bytes()[..n]);
        for _ in n..size {
            self.u8(0);
        }
        self
    }
    pub fn as_slice(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

fn u16_at(p: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([p[i], p[i + 1]])
}
fn f32_at(p: &[u8], i: usize) -> f32 {
    f32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]])
}
fn text_at(p: &[u8], i: usize, size: usize) -> heapless::String<16> {
    let raw = &p[i..i + size];
    let n = raw.iter().position(|&b| b == 0).unwrap_or(size);
    let mut s = heapless::String::new();
    let _ = s.push_str(core::str::from_utf8(&raw[..n]).unwrap_or(""));
    s
}

// ---------------------------------------------------------------- messages we send

pub fn heartbeat(
    custom_mode: u32,
    mav_type: u8,
    autopilot: u8,
    base_mode: u8,
    system_status: u8,
) -> Writer {
    let mut w = Writer::default();
    w.u32(custom_mode)
        .u8(mav_type)
        .u8(autopilot)
        .u8(base_mode)
        .u8(system_status)
        .u8(3);
    w
}

#[allow(clippy::too_many_arguments)]
pub fn sys_status(
    present: u32,
    enabled: u32,
    health: u32,
    load: u16,
    voltage_mv: u16,
    current_ca: i16,
    remaining: i8,
) -> Writer {
    let mut w = Writer::default();
    w.u32(present)
        .u32(enabled)
        .u32(health)
        .u16(load)
        .u16(voltage_mv)
        .i16(current_ca);
    w.u16(0).u16(0).u16(0).u16(0).u16(0).u16(0).i8(remaining);
    w.u32(0).u32(0).u32(0);
    w
}

pub fn attitude(t_ms: u32, roll: f32, pitch: f32, yaw: f32, p: f32, q: f32, r: f32) -> Writer {
    let mut w = Writer::default();
    w.u32(t_ms)
        .f32(roll)
        .f32(pitch)
        .f32(yaw)
        .f32(p)
        .f32(q)
        .f32(r);
    w
}

#[allow(clippy::too_many_arguments)]
pub fn global_position_int(
    t_ms: u32,
    lat_e7: i32,
    lon_e7: i32,
    alt_mm: i32,
    rel_alt_mm: i32,
    hdg_cdeg: u16,
) -> Writer {
    let mut w = Writer::default();
    w.u32(t_ms)
        .i32(lat_e7)
        .i32(lon_e7)
        .i32(alt_mm)
        .i32(rel_alt_mm)
        .i16(0)
        .i16(0)
        .i16(0)
        .u16(hdg_cdeg);
    w
}

pub fn vfr_hud(
    airspeed: f32,
    groundspeed: f32,
    heading: i16,
    throttle: u16,
    alt: f32,
    climb: f32,
) -> Writer {
    let mut w = Writer::default();
    w.f32(airspeed)
        .f32(groundspeed)
        .f32(alt)
        .f32(climb)
        .i16(heading)
        .u16(throttle);
    w
}

#[allow(clippy::too_many_arguments)]
pub fn gps_raw_int(
    t_us: u64,
    fix_type: u8,
    lat_e7: i32,
    lon_e7: i32,
    alt_mm: i32,
    vel_cms: u16,
    cog_cdeg: u16,
    sats: u8,
) -> Writer {
    let mut w = Writer::default();
    w.u64(t_us)
        .i32(lat_e7)
        .i32(lon_e7)
        .i32(alt_mm)
        .u16(u16::MAX)
        .u16(u16::MAX)
        .u16(vel_cms)
        .u16(cog_cdeg);
    w.u8(fix_type).u8(sats);
    w.i32(0).u32(0).u32(0).u32(0).u32(0).u16(0);
    w
}

pub fn param_value(id: &str, value: f32, param_type: u8, count: u16, index: u16) -> Writer {
    let mut w = Writer::default();
    w.f32(value)
        .u16(count)
        .u16(index)
        .text(id, 16)
        .u8(param_type);
    w
}

pub fn command_ack(command: u16, result: u8, target_system: u8, target_component: u8) -> Writer {
    let mut w = Writer::default();
    w.u16(command)
        .u8(result)
        .u8(0)
        .i32(0)
        .u8(target_system)
        .u8(target_component);
    w
}

// For tests and simulators.
pub fn rc_channels_override(target_system: u8, target_component: u8, ch: [u16; 8]) -> Writer {
    let mut w = Writer::default();
    for c in ch {
        w.u16(c);
    }
    w.u8(target_system).u8(target_component);
    for _ in 0..10 {
        w.u16(0);
    }
    w
}

pub fn param_set(
    target_system: u8,
    target_component: u8,
    id: &str,
    value: f32,
    param_type: u8,
) -> Writer {
    let mut w = Writer::default();
    w.f32(value)
        .u8(target_system)
        .u8(target_component)
        .text(id, 16)
        .u8(param_type);
    w
}

// ---------------------------------------------------------------- messages we receive

pub struct RcOverride {
    pub ch: [u16; 8],
    pub target_system: u8,
}
pub fn decode_rc_override(p: &[u8]) -> RcOverride {
    let mut ch = [0u16; 8];
    for (i, c) in ch.iter_mut().enumerate() {
        *c = u16_at(p, 2 * i);
    }
    RcOverride {
        ch,
        target_system: p[16],
    }
}

/// (rssi, remrssi)
pub fn decode_radio_status(p: &[u8]) -> (u8, u8) {
    (p[4], p[5])
}

/// Heartbeat `type` field.
pub fn decode_heartbeat_type(p: &[u8]) -> u8 {
    p[4]
}

pub struct ParamSet {
    pub value: f32,
    pub target_system: u8,
    pub id: heapless::String<16>,
}
pub fn decode_param_set(p: &[u8]) -> ParamSet {
    ParamSet {
        value: f32_at(p, 0),
        target_system: p[4],
        id: text_at(p, 6, 16),
    }
}

pub struct ParamRequestRead {
    pub index: i16,
    pub target_system: u8,
    pub id: heapless::String<16>,
}
pub fn decode_param_request_read(p: &[u8]) -> ParamRequestRead {
    ParamRequestRead {
        index: u16_at(p, 0) as i16,
        target_system: p[2],
        id: text_at(p, 4, 16),
    }
}

/// target_system of PARAM_REQUEST_LIST
pub fn decode_param_request_list_target(p: &[u8]) -> u8 {
    p[0]
}

pub struct CommandLong {
    pub param1: f32,
    pub command: u16,
    pub target_system: u8,
}
pub fn decode_command_long(p: &[u8]) -> CommandLong {
    CommandLong {
        param1: f32_at(p, 0),
        command: u16_at(p, 28),
        target_system: p[30],
    }
}

pub fn decode_param_value(p: &[u8]) -> (f32, heapless::String<16>) {
    (f32_at(p, 0), text_at(p, 8, 16))
}
