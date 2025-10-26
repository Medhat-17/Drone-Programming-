#include <iostream>
#include <vector>
#include <iomanip>
#include <sstream>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>

namespace SimulatedMavlinkProtocol {

    using std::uint8_t;
    using std::uint16_t;
    using std::uint32_t;
    using std::int16_t;
    using std::int32_t;
    using std::size_t;

    constexpr uint8_t MAVLINK_STX = 0xFD;
    constexpr uint8_t MAVLINK_SYS_ID = 200;
    constexpr uint8_t MAVLINK_COMP_ID = 1;
    constexpr uint16_t MAVLINK_CRC_EXTRA_HEARTBEAT = 50;
    constexpr uint16_t MAVLINK_CRC_EXTRA_ATTITUDE = 39;
    constexpr uint16_t MAVLINK_CRC_EXTRA_VFR_HUD = 20;
    constexpr uint16_t MAVLINK_CRC_EXTRA_GLOBAL_POSITION_INT = 104;
    constexpr uint16_t MAVLINK_CRC_EXTRA_SYSTEM_TIME = 137;
    constexpr uint16_t MAVLINK_CRC_EXTRA_PARAM_VALUE = 92;
    constexpr uint16_t MAVLINK_CRC_EXTRA_COMMAND_LONG = 42;

    constexpr uint32_t MAVLINK_MESSAGE_ID_HEARTBEAT = 0;
    constexpr uint32_t MAVLINK_MESSAGE_ID_ATTITUDE = 30;
    constexpr uint32_t MAVLINK_MESSAGE_ID_VFR_HUD = 74;
    constexpr uint32_t MAVLINK_MESSAGE_ID_GLOBAL_POSITION_INT = 33;
    constexpr uint32_t MAVLINK_MESSAGE_ID_SYSTEM_TIME = 2;
    constexpr uint32_t MAVLINK_MESSAGE_ID_PARAM_VALUE = 22;
    constexpr uint32_t MAVLINK_MESSAGE_ID_COMMAND_LONG = 76;

    enum MAV_TYPE : uint8_t {
        MAV_TYPE_QUADROTOR = 2
    };

    enum MAV_AUTOPILOT : uint8_t {
        MAV_AUTOPILOT_PX4 = 12
    };

    enum MAV_STATE : uint8_t {
        MAV_STATE_ACTIVE = 4
    };

    enum MAV_MODE_FLAG : uint8_t {
        MAV_MODE_FLAG_CUSTOM = 1,
        MAV_MODE_FLAG_SAFETY_ARMED = 128
    };

    enum MAV_CMD : uint16_t {
        MAV_CMD_NAV_WAYPOINT = 16,
        MAV_CMD_COMPONENT_ARM_DISARM = 400
    };

    struct mavlink_heartbeat_t {
        uint32_t custom_mode;
        uint8_t type;
        uint8_t autopilot;
        uint8_t base_mode;
        uint8_t system_status;
        uint8_t mavlink_version;
    };

    struct mavlink_attitude_t {
        uint32_t time_boot_ms;
        float roll;
        float pitch;
        float yaw;
        float rollspeed;
        float pitchspeed;
        float yawspeed;
    };

    struct mavlink_vfr_hud_t {
        float air_speed;
        float ground_speed;
        int16_t heading;
        float throttle;
        float alt;
        float climb;
    };

    struct mavlink_global_position_int_t {
        uint32_t time_boot_ms;
        int32_t lat;
        int32_t lon;
        int32_t alt;
        int32_t relative_alt;
        int16_t vx;
        int16_t vy;
        int16_t vz;
        uint16_t hdg;
    };

    struct mavlink_system_time_t {
        uint64_t time_unix_usec;
        uint32_t time_boot_ms;
    };

    struct mavlink_param_value_t {
        float param_value;
        uint16_t param_count;
        uint16_t param_index;
        char param_id[16];
        uint8_t param_type;
    };

    struct mavlink_command_long_t {
        float param1;
        float param2;
        float param3;
        float param4;
        float param5;
        float param6;
        float param7;
        uint16_t command;
        uint8_t target_system;
        uint8_t target_component;
        uint8_t confirmation;
    };

    struct mavlink_message_t {
        uint8_t magic;
        uint8_t len;
        uint8_t incompatibility_flags;
        uint8_t compatibility_flags;
        uint8_t seq;
        uint8_t sysid;
        uint8_t compid;
        uint32_t msgid;
        uint8_t payload[255];
        uint16_t checksum;
    };

    struct ControlSetpoints {
        float roll_rad;
        float pitch_rad;
        float altitude_m;
        float ground_speed_mps;
    };

    class PIDController {
    public:
        float kp;
        float ki;
        float kd;
        float integral_sum;
        float previous_error;
        float output_limit;
        float integral_limit;

        PIDController(float p, float i, float d, float out_lim, float int_lim)
            : kp(p), ki(i), kd(d), integral_sum(0.0f), previous_error(0.0f), output_limit(out_lim), integral_limit(int_lim) {}

        float update(float setpoint, float measured_value, float dt) {
            if (dt <= 0.0f) return 0.0f;

            float error = setpoint - measured_value;
            integral_sum += error * dt;
            if (integral_sum > integral_limit) integral_sum = integral_limit;
            if (integral_sum < -integral_limit) integral_sum = -integral_limit;

            float derivative = (error - previous_error) / dt;

            float output = kp * error + ki * integral_sum + kd * derivative;

            previous_error = error;

            if (output > output_limit) output = output_limit;
            if (output < -output_limit) output = -output_limit;

            return output;
        }

        void reset() {
            integral_sum = 0.0f;
            previous_error = 0.0f;
        }
    };

    struct MavSystemState {
        uint32_t boot_ms;
        uint8_t sequence_number;
        float current_roll;
        float current_pitch;
        float current_yaw;
        float roll_rate;
        float pitch_rate;
        float altitude_msl;
        float vertical_speed;
        float ground_speed_mps;
        int32_t latitude_deg_e7;
        int32_t longitude_deg_e7;
        uint8_t is_armed;
        uint32_t current_custom_mode;
        ControlSetpoints setpoints;
        PIDController roll_pid;
        PIDController pitch_pid;
        PIDController alt_pid;

        MavSystemState()
            : boot_ms(0), sequence_number(0), current_roll(0.0f), current_pitch(0.0f), current_yaw(0.0f),
              roll_rate(0.0f), pitch_rate(0.0f), altitude_msl(5.0f), vertical_speed(0.0f), ground_speed_mps(0.0f),
              latitude_deg_e7(473977400), longitude_deg_e7(85455900), is_armed(0), current_custom_mode(4),
              setpoints{0.0f, 0.0f, 5.0f, 0.0f},
              roll_pid(2.0f, 0.0f, 0.1f, M_PI / 4.0f, 0.0f),
              pitch_pid(2.0f, 0.0f, 0.1f, M_PI / 4.0f, 0.0f),
              alt_pid(0.8f, 0.05f, 0.0f, 5.0f, 2.0f) {}
    };

    uint16_t calculate_crc(const uint8_t* pBuffer, uint16_t length) {
        uint16_t crc_accum = 0xFFFF;
        for (uint16_t i = 0; i < length; i++) {
            uint8_t tmp = pBuffer[i] ^ (uint8_t)(crc_accum & 0xFF);
            tmp ^= (tmp << 4);
            crc_accum = (crc_accum >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4);
        }
        return crc_accum;
    }

    void bytes_to_payload(const void* data, size_t size, uint8_t* payload, size_t offset) {
        std::memcpy(payload + offset, data, size);
    }

    void payload_to_bytes(const uint8_t* payload, size_t size, void* data, size_t offset) {
        std::memcpy(data, payload + offset, size);
    }

    std::vector<uint8_t> finalize_message(const mavlink_message_t* msg) {
        std::vector<uint8_t> buffer;
        buffer.reserve(msg->len + 12);
        buffer.push_back(msg->magic);
        buffer.push_back(msg->len);
        buffer.push_back(msg->incompatibility_flags);
        buffer.push_back(msg->compatibility_flags);
        buffer.push_back(msg->seq);
        buffer.push_back(msg->sysid);
        buffer.push_back(msg->compid);
        buffer.push_back((uint8_t)(msg->msgid & 0xFF));
        buffer.push_back((uint8_t)((msg->msgid >> 8) & 0xFF));
        buffer.push_back((uint8_t)((msg->msgid >> 16) & 0xFF));
        buffer.push_back((uint8_t)((msg->msgid >> 24) & 0xFF));
        for (uint8_t i = 0; i < msg->len; i++) {
            buffer.push_back(msg->payload[i]);
        }
        buffer.push_back((uint8_t)(msg->checksum & 0xFF));
        buffer.push_back((uint8_t)(msg->checksum >> 8));
        return buffer;
    }

    uint16_t calculate_msg_crc(const mavlink_message_t* msg, uint16_t crc_extra) {
        std::vector<uint8_t> buffer;
        buffer.reserve(msg->len + 12);
        buffer.push_back(msg->len);
        buffer.push_back(msg->incompatibility_flags);
        buffer.push_back(msg->compatibility_flags);
        buffer.push_back(msg->seq);
        buffer.push_back(msg->sysid);
        buffer.push_back(msg->compid);
        buffer.push_back((uint8_t)(msg->msgid & 0xFF));
        buffer.push_back((uint8_t)((msg->msgid >> 8) & 0xFF));
        buffer.push_back((uint8_t)((msg->msgid >> 16) & 0xFF));
        buffer.push_back((uint8_t)((msg->msgid >> 24) & 0xFF));
        for (uint8_t i = 0; i < msg->len; i++) {
            buffer.push_back(msg->payload[i]);
        }
        uint8_t crc_extra_bytes[2];
        crc_extra_bytes[0] = (uint8_t)(crc_extra & 0xFF);
        crc_extra_bytes[1] = (uint8_t)(crc_extra >> 8);
        buffer.push_back(crc_extra_bytes[0]);
        buffer.push_back(crc_extra_bytes[1]);
        return calculate_crc(buffer.data(), buffer.size());
    }

    // PACKING FUNCTIONS

    std::vector<uint8_t> pack_heartbeat(MavSystemState& state) {
        mavlink_message_t msg{};
        mavlink_heartbeat_t hb{};
        hb.custom_mode = state.current_custom_mode;
        hb.type = MAV_TYPE_QUADROTOR;
        hb.autopilot = MAV_AUTOPILOT_PX4;
        hb.base_mode = (state.is_armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0) | MAV_MODE_FLAG_CUSTOM;
        hb.system_status = MAV_STATE_ACTIVE;
        hb.mavlink_version = 3;

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_heartbeat_t);
        msg.seq = state.sequence_number++;
        msg.sysid = MAVLINK_SYS_ID;
        msg.compid = MAVLINK_COMP_ID;
        msg.msgid = MAVLINK_MESSAGE_ID_HEARTBEAT;

        size_t offset = 0;
        bytes_to_payload(&hb.custom_mode, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&hb.type, 1, msg.payload, offset); offset += 1;
        bytes_to_payload(&hb.autopilot, 1, msg.payload, offset); offset += 1;
        bytes_to_payload(&hb.base_mode, 1, msg.payload, offset); offset += 1;
        bytes_to_payload(&hb.system_status, 1, msg.payload, offset); offset += 1;
        bytes_to_payload(&hb.mavlink_version, 1, msg.payload, offset); offset += 1;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_HEARTBEAT);
        return finalize_message(&msg);
    }

    std::vector<uint8_t> pack_attitude(MavSystemState& state) {
        mavlink_message_t msg{};
        mavlink_attitude_t att{};
        att.time_boot_ms = state.boot_ms;
        att.roll = state.current_roll;
        att.pitch = state.current_pitch;
        att.yaw = state.current_yaw;
        att.rollspeed = state.roll_rate;
        att.pitchspeed = state.pitch_rate;
        att.yawspeed = 0.0f;

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_attitude_t);
        msg.seq = state.sequence_number++;
        msg.sysid = MAVLINK_SYS_ID;
        msg.compid = MAVLINK_COMP_ID;
        msg.msgid = MAVLINK_MESSAGE_ID_ATTITUDE;

        size_t offset = 0;
        bytes_to_payload(&att.time_boot_ms, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&att.roll, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&att.pitch, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&att.yaw, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&att.rollspeed, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&att.pitchspeed, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&att.yawspeed, 4, msg.payload, offset); offset += 4;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_ATTITUDE);
        return finalize_message(&msg);
    }

    std::vector<uint8_t> pack_vfr_hud(MavSystemState& state) {
        mavlink_message_t msg{};
        mavlink_vfr_hud_t vfr{};
        vfr.air_speed = state.ground_speed_mps * 1.05f;
        vfr.ground_speed = state.ground_speed_mps;
        vfr.heading = (int16_t)(state.current_yaw * 180.0f / M_PI);
        vfr.throttle = state.is_armed ? 75.0f : 0.0f;
        vfr.alt = state.altitude_msl;
        vfr.climb = state.vertical_speed;

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_vfr_hud_t);
        msg.seq = state.sequence_number++;
        msg.sysid = MAVLINK_SYS_ID;
        msg.compid = MAVLINK_COMP_ID;
        msg.msgid = MAVLINK_MESSAGE_ID_VFR_HUD;

        size_t offset = 0;
        bytes_to_payload(&vfr.air_speed, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&vfr.ground_speed, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&vfr.heading, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&vfr.throttle, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&vfr.alt, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&vfr.climb, 4, msg.payload, offset); offset += 4;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_VFR_HUD);
        return finalize_message(&msg);
    }

    std::vector<uint8_t> pack_global_position_int(MavSystemState& state) {
        mavlink_message_t msg{};
        mavlink_global_position_int_t pos{};
        pos.time_boot_ms = state.boot_ms;
        pos.lat = state.latitude_deg_e7;
        pos.lon = state.longitude_deg_e7;
        pos.alt = (int32_t)(state.altitude_msl * 1000.0f);
        pos.relative_alt = pos.alt;
        pos.vx = (int16_t)(state.ground_speed_mps * 100.0f * cos(state.current_yaw));
        pos.vy = (int16_t)(state.ground_speed_mps * 100.0f * sin(state.current_yaw));
        pos.vz = (int16_t)(state.vertical_speed * 100.0f);
        pos.hdg = (uint16_t)((std::fmod(state.current_yaw, 2 * M_PI) + 2 * M_PI) * 180.0f / M_PI * 100.0f);

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_global_position_int_t);
        msg.seq = state.sequence_number++;
        msg.sysid = MAVLINK_SYS_ID;
        msg.compid = MAVLINK_COMP_ID;
        msg.msgid = MAVLINK_MESSAGE_ID_GLOBAL_POSITION_INT;

        size_t offset = 0;
        bytes_to_payload(&pos.time_boot_ms, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&pos.lat, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&pos.lon, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&pos.alt, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&pos.relative_alt, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&pos.vx, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&pos.vy, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&pos.vz, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&pos.hdg, 2, msg.payload, offset); offset += 2;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_GLOBAL_POSITION_INT);
        return finalize_message(&msg);
    }

    std::vector<uint8_t> pack_system_time(MavSystemState& state) {
        mavlink_message_t msg{};
        mavlink_system_time_t st{};
        auto now = std::chrono::system_clock::now();
        st.time_unix_usec = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
        st.time_boot_ms = state.boot_ms;

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_system_time_t);
        msg.seq = state.sequence_number++;
        msg.sysid = MAVLINK_SYS_ID;
        msg.compid = MAVLINK_COMP_ID;
        msg.msgid = MAVLINK_MESSAGE_ID_SYSTEM_TIME;

        size_t offset = 0;
        bytes_to_payload(&st.time_unix_usec, 8, msg.payload, offset); offset += 8;
        bytes_to_payload(&st.time_boot_ms, 4, msg.payload, offset); offset += 4;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_SYSTEM_TIME);
        return finalize_message(&msg);
    }

    std::vector<uint8_t> pack_param_value(MavSystemState& state) {
        mavlink_message_t msg{};
        mavlink_param_value_t pv{};
        pv.param_value = state.is_armed ? 1.0f : 0.0f;
        pv.param_count = 1;
        pv.param_index = 0;
        std::strncpy(pv.param_id, "ARM_STATE", 16);
        pv.param_type = 9;

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_param_value_t);
        msg.seq = state.sequence_number++;
        msg.sysid = MAVLINK_SYS_ID;
        msg.compid = MAVLINK_COMP_ID;
        msg.msgid = MAVLINK_MESSAGE_ID_PARAM_VALUE;

        size_t offset = 0;
        bytes_to_payload(&pv.param_value, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&pv.param_count, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&pv.param_index, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&pv.param_id, 16, msg.payload, offset); offset += 16;
        bytes_to_payload(&pv.param_type, 1, msg.payload, offset); offset += 1;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_PARAM_VALUE);
        return finalize_message(&msg);
    }

    // UNPACKING FUNCTIONS

    bool unpack_command_long(const mavlink_message_t* msg, mavlink_command_long_t& cmd) {
        if (msg->msgid != MAVLINK_MESSAGE_ID_COMMAND_LONG || msg->len < sizeof(mavlink_command_long_t)) {
            return false;
        }

        size_t offset = 0;
        payload_to_bytes(msg->payload, 4, &cmd.param1, offset); offset += 4;
        payload_to_bytes(msg->payload, 4, &cmd.param2, offset); offset += 4;
        payload_to_bytes(msg->payload, 4, &cmd.param3, offset); offset += 4;
        payload_to_bytes(msg->payload, 4, &cmd.param4, offset); offset += 4;
        payload_to_bytes(msg->payload, 4, &cmd.param5, offset); offset += 4;
        payload_to_bytes(msg->payload, 4, &cmd.param6, offset); offset += 4;
        payload_to_bytes(msg->payload, 4, &cmd.param7, offset); offset += 4;
        payload_to_bytes(msg->payload, 2, &cmd.command, offset); offset += 2;
        payload_to_bytes(msg->payload, 1, &cmd.target_system, offset); offset += 1;
        payload_to_bytes(msg->payload, 1, &cmd.target_component, offset); offset += 1;
        payload_to_bytes(msg->payload, 1, &cmd.confirmation, offset); offset += 1;
        return true;
    }

    // SIMULATED TRANSPORT LAYER

    void send_mavlink_message(const std::vector<uint8_t>& buffer) {
        std::cout << "[TX] ";
        for (uint8_t byte : buffer) {
            std::cout << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << (int)byte << " ";
        }
        std::cout << std::dec << " (Size: " << buffer.size() << " bytes)" << std::endl;
    }

    // SIMULATED RECEIVE PARSER

    class MavlinkParser {
    public:
        enum ParseState {
            WAIT_FOR_STX,
            WAIT_FOR_LEN,
            WAIT_FOR_INCOMPAT_FLAGS,
            WAIT_FOR_COMPAT_FLAGS,
            WAIT_FOR_SEQ,
            WAIT_FOR_SYSID,
            WAIT_FOR_COMPID,
            WAIT_FOR_MSGID_0,
            WAIT_FOR_MSGID_1,
            WAIT_FOR_MSGID_2,
            WAIT_FOR_MSGID_3,
            WAIT_FOR_PAYLOAD,
            WAIT_FOR_CRC_LOW,
            WAIT_FOR_CRC_HIGH
        };

        MavlinkParser() : state(WAIT_FOR_STX), payload_idx(0) {
            std::memset(&current_msg, 0, sizeof(current_msg));
        }

        bool parse_byte(uint8_t byte, mavlink_message_t& parsed_msg) {
            switch (state) {
                case WAIT_FOR_STX:
                    if (byte == MAVLINK_STX) {
                        current_msg.magic = byte;
                        state = WAIT_FOR_LEN;
                    }
                    break;
                case WAIT_FOR_LEN:
                    current_msg.len = byte;
                    state = WAIT_FOR_INCOMPAT_FLAGS;
                    break;
                case WAIT_FOR_INCOMPAT_FLAGS:
                    current_msg.incompatibility_flags = byte;
                    state = WAIT_FOR_COMPAT_FLAGS;
                    break;
                case WAIT_FOR_COMPAT_FLAGS:
                    current_msg.compatibility_flags = byte;
                    state = WAIT_FOR_SEQ;
                    break;
                case WAIT_FOR_SEQ:
                    current_msg.seq = byte;
                    state = WAIT_FOR_SYSID;
                    break;
                case WAIT_FOR_SYSID:
                    current_msg.sysid = byte;
                    state = WAIT_FOR_COMPID;
                    break;
                case WAIT_FOR_COMPID:
                    current_msg.compid = byte;
                    state = WAIT_FOR_MSGID_0;
                    break;
                case WAIT_FOR_MSGID_0:
                    current_msg.msgid = byte;
                    state = WAIT_FOR_MSGID_1;
                    break;
                case WAIT_FOR_MSGID_1:
                    current_msg.msgid |= ((uint32_t)byte << 8);
                    state = WAIT_FOR_MSGID_2;
                    break;
                case WAIT_FOR_MSGID_2:
                    current_msg.msgid |= ((uint32_t)byte << 16);
                    state = WAIT_FOR_MSGID_3;
                    break;
                case WAIT_FOR_MSGID_3:
                    current_msg.msgid |= ((uint32_t)byte << 24);
                    payload_idx = 0;
                    if (current_msg.len == 0) {
                        state = WAIT_FOR_CRC_LOW;
                    } else {
                        state = WAIT_FOR_PAYLOAD;
                    }
                    break;
                case WAIT_FOR_PAYLOAD:
                    current_msg.payload[payload_idx++] = byte;
                    if (payload_idx >= current_msg.len) {
                        state = WAIT_FOR_CRC_LOW;
                    }
                    break;
                case WAIT_FOR_CRC_LOW:
                    current_msg.checksum = byte;
                    state = WAIT_FOR_CRC_HIGH;
                    break;
                case WAIT_FOR_CRC_HIGH:
                    current_msg.checksum |= ((uint16_t)byte << 8);
                    parsed_msg = current_msg;
                    state = WAIT_FOR_STX;
                    return true;
            }
            return false;
        }

    private:
        ParseState state;
        mavlink_message_t current_msg;
        uint8_t payload_idx;
    };

    void process_incoming_command(const mavlink_message_t& msg, MavSystemState& state) {
        if (msg.sysid != 1 || msg.compid != 1) {
            std::cout << "--- [RX] Ignoring command from non-GCS system ID: " << (int)msg.sysid << std::endl;
            return;
        }

        if (msg.msgid == MAVLINK_MESSAGE_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd;
            if (unpack_command_long(&msg, cmd)) {
                std::cout << "--- [RX] COMMAND_LONG received. Command: " << cmd.command << std::endl;
                if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM) {
                    if (cmd.param1 == 1.0f) {
                        state.is_armed = 1;
                        state.alt_pid.reset();
                        std::cout << "--- [RX] COMMAND_LONG: Vehicle ARMED." << std::endl;
                    } else if (cmd.param1 == 0.0f) {
                        state.is_armed = 0;
                        state.setpoints.altitude_m = state.altitude_msl;
                        state.alt_pid.reset();
                        std::cout << "--- [RX] COMMAND_LONG: Vehicle DISARMED." << std::endl;
                    }
                } else if (cmd.command == MAV_CMD_NAV_WAYPOINT) {
                    std::cout << "--- [RX] COMMAND_LONG: NAV_WAYPOINT to LAT=" << cmd.param5 << " LON=" << cmd.param6 << " ALT=" << cmd.param7 << std::endl;
                    state.setpoints.altitude_m = cmd.param7;
                    state.current_custom_mode = 3;
                } else {
                    std::cout << "--- [RX] COMMAND_LONG: Unknown command: " << cmd.command << std::endl;
                }
            }
        } else {
            std::cout << "--- [RX] Received unhandled MAVLink message ID: " << msg.msgid << std::endl;
        }
    }

    std::vector<uint8_t> create_simulated_command(uint32_t cycle) {
        mavlink_message_t msg{};
        mavlink_command_long_t cmd{};

        if (cycle % 2 == 0) {
            cmd.command = MAV_CMD_COMPONENT_ARM_DISARM;
            cmd.param1 = 1.0f;
            cmd.param2 = 0.0f;
        } else if (cycle % 4 == 1) {
            cmd.command = MAV_CMD_NAV_WAYPOINT;
            cmd.param5 = 47.3980000f;
            cmd.param6 = 8.5456000f;
            cmd.param7 = 50.0f;
        } else {
             cmd.command = MAV_CMD_NAV_WAYPOINT;
            cmd.param5 = 47.3970000f;
            cmd.param6 = 8.5450000f;
            cmd.param7 = 20.0f;
        }


        cmd.target_system = MAVLINK_SYS_ID;
        cmd.target_component = MAVLINK_COMP_ID;
        cmd.confirmation = 0;
        cmd.param3 = cmd.param4 = 0.0f;

        msg.magic = MAVLINK_STX;
        msg.len = sizeof(mavlink_command_long_t);
        msg.seq = 0;
        msg.sysid = 1;
        msg.compid = 1;
        msg.msgid = MAVLINK_MESSAGE_ID_COMMAND_LONG;

        size_t offset = 0;
        bytes_to_payload(&cmd.param1, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.param2, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.param3, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.param4, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.param5, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.param6, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.param7, 4, msg.payload, offset); offset += 4;
        bytes_to_payload(&cmd.command, 2, msg.payload, offset); offset += 2;
        bytes_to_payload(&cmd.target_system, 1, msg.payload, offset); offset += 1;
        bytes_to_payload(&cmd.target_component, 1, msg.payload, offset); offset += 1;
        bytes_to_payload(&cmd.confirmation, 1, msg.payload, offset); offset += 1;

        msg.checksum = calculate_msg_crc(&msg, MAVLINK_CRC_EXTRA_COMMAND_LONG);

        return finalize_message(&msg);
    }

    void simulate_physics(MavSystemState& state, float delta_t) {
        if (delta_t <= 0.0f) return;

        static float roll_thrust = 0.0f;
        static float pitch_thrust = 0.0f;
        static float vertical_thrust = 0.0f;
        static float last_alt = state.altitude_msl;

        if (state.is_armed) {
            if (state.current_custom_mode == 3) {
                vertical_thrust = state.alt_pid.update(state.setpoints.altitude_m, state.altitude_msl, delta_t);
                roll_thrust = state.roll_pid.update(state.setpoints.roll_rad, state.current_roll, delta_t);
                pitch_thrust = state.pitch_pid.update(state.setpoints.pitch_rad, state.current_pitch, delta_t);

                state.vertical_speed += (vertical_thrust - 9.81f) * delta_t * 0.5f;
                if (state.vertical_speed > 5.0f) state.vertical_speed = 5.0f;
                if (state.vertical_speed < -5.0f) state.vertical_speed = -5.0f;

                state.roll_rate += roll_thrust * delta_t * 5.0f;
                state.pitch_rate += pitch_thrust * delta_t * 5.0f;

                state.current_roll += state.roll_rate * delta_t;
                state.current_pitch += state.pitch_rate * delta_t;

                if (state.current_roll > M_PI / 4.0f) state.current_roll = M_PI / 4.0f;
                if (state.current_roll < -M_PI / 4.0f) state.current_roll = -M_PI / 4.0f;
                if (state.current_pitch > M_PI / 4.0f) state.current_pitch = M_PI / 4.0f;
                if (state.current_pitch < -M_PI / 4.0f) state.current_pitch = -M_PI / 4.0f;

                state.current_roll *= (1.0f - 0.05f * delta_t);
                state.current_pitch *= (1.0f - 0.05f * delta_t);
                state.roll_rate *= (1.0f - 0.1f * delta_t);
                state.pitch_rate *= (1.0f - 0.1f * delta_t);

                state.altitude_msl += state.vertical_speed * delta_t;
                if (state.altitude_msl < 0.1f) {
                    state.altitude_msl = 0.1f;
                    state.vertical_speed = 0.0f;
                }

                float horizontal_accel = 0.5f;
                state.ground_speed_mps += horizontal_accel * delta_t;
                if (state.ground_speed_mps > 15.0f) state.ground_speed_mps = 15.0f;

                float angular_change = (state.ground_speed_mps / (6371000.0f + state.altitude_msl)) * 180.0f / M_PI * delta_t;
                float lat_change = (state.ground_speed_mps * cos(state.current_yaw)) / 111320.0f * delta_t;
                float lon_change = (state.ground_speed_mps * sin(state.current_yaw)) / (111320.0f * cos(state.latitude_deg_e7 / 1e7 * M_PI / 180.0f)) * delta_t;

                state.latitude_deg_e7 += (int32_t)(lat_change * 1e7);
                state.longitude_deg_e7 += (int32_t)(lon_change * 1e7);
                state.current_yaw += 0.01f * delta_t;

            } else {
                state.vertical_speed += (-9.81f) * delta_t;
                state.altitude_msl += state.vertical_speed * delta_t;
                if (state.altitude_msl < 0.1f) {
                    state.altitude_msl = 0.1f;
                    state.vertical_speed = 0.0f;
                }
                state.current_roll *= 0.9f;
                state.current_pitch *= 0.9f;
                state.current_yaw += 0.005f * delta_t;
            }
        } else {
            state.vertical_speed = 0.0f;
            state.ground_speed_mps = 0.0f;
            state.current_roll = state.current_pitch = state.roll_rate = state.pitch_rate = 0.0f;
        }

        if (state.current_yaw > M_PI) state.current_yaw -= 2 * M_PI;
        if (state.current_yaw < -M_PI) state.current_yaw += 2 * M_PI;
    }
}

int main() {
    using namespace SimulatedMavlinkProtocol;
    std::cout << "Simulated MAVLink Flight Controller (MAV_SYS_ID: " << (int)MAVLINK_SYS_ID << ")" << std::endl;

    MavSystemState flight_controller_state{};

    auto start_time = std::chrono::steady_clock::now();
    uint32_t last_1hz_time = 0;
    uint32_t last_4hz_time = 0;
    uint32_t last_10hz_time = 0;
    uint32_t last_20hz_time = 0;
    uint32_t last_command_time = 0;
    uint32_t loop_start_ms;
    uint32_t command_cycle_count = 0;
    const float TIME_STEP_S = 0.01f;

    MavlinkParser parser;
    std::vector<uint8_t> incoming_command_buffer;
    size_t command_buffer_index = 0;

    for (int i = 0; i < 2000; ++i) {
        auto current_time = std::chrono::steady_clock::now();
        loop_start_ms = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
        uint32_t delta_ms = loop_start_ms - flight_controller_state.boot_ms;
        flight_controller_state.boot_ms = loop_start_ms;

        simulate_physics(flight_controller_state, delta_ms / 1000.0f);

        if (flight_controller_state.boot_ms - last_command_time > 15000) {
            command_cycle_count++;
            incoming_command_buffer = create_simulated_command(command_cycle_count);
            command_buffer_index = 0;
            last_command_time = flight_controller_state.boot_ms;
        }

        if (command_buffer_index < incoming_command_buffer.size()) {
            mavlink_message_t received_msg;
            if (parser.parse_byte(incoming_command_buffer[command_buffer_index++], received_msg)) {
                process_incoming_command(received_msg, flight_controller_state);
            }
        } else if (command_buffer_index > 0) {
            command_buffer_index = 0;
        }

        if (flight_controller_state.boot_ms - last_1hz_time >= 1000) {
            send_mavlink_message(pack_system_time(flight_controller_state));
            send_mavlink_message(pack_param_value(flight_controller_state));
            last_1hz_time = flight_controller_state.boot_ms;
        }

        if (flight_controller_state.boot_ms - last_4hz_time >= 250) {
            send_mavlink_message(pack_global_position_int(flight_controller_state));
            last_4hz_time = flight_controller_state.boot_ms;
        }

        if (flight_controller_state.boot_ms - last_10hz_time >= 100) {
            send_mavlink_message(pack_heartbeat(flight_controller_state));
            send_mavlink_message(pack_vfr_hud(flight_controller_state));
            last_10hz_time = flight_controller_state.boot_ms;
        }

        if (flight_controller_state.boot_ms - last_20hz_time >= 50) {
            send_mavlink_message(pack_attitude(flight_controller_state));
            last_20hz_time = flight_controller_state.boot_ms;
        }

        if (i % 20 == 0) {
            std::cout << "\n[SIM TIME: " << std::fixed << std::setprecision(2) << flight_controller_state.boot_ms / 1000.0f
                      << "s | ARMED: " << (flight_controller_state.is_armed ? "YES" : "NO")
                      << " | ALT: " << flight_controller_state.altitude_msl << "m | V_SPD: " << flight_controller_state.vertical_speed
                      << "m/s | RLL/PCH: " << std::fixed << std::setprecision(1) << flight_controller_state.current_roll * 57.3f << "/" << flight_controller_state.current_pitch * 57.3f << "deg]" << std::endl;
        }
    }

    std::cout << "Simulation complete after 2000 cycles." << std::endl;
    return 0;
}
