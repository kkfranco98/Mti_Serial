#include "Mti_Serial.h"

#include <cmath>
#include <string.h>

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_timer.h>
#endif

namespace
{
constexpr size_t OUTPUT_ENTRY_SIZE = 4;
constexpr size_t MAX_OUTPUT_ENTRIES = 32;
constexpr uint8_t MID_REQ_AVAILABLE_FILTER_PROFILES = 0x62;
constexpr uint8_t MID_AVAILABLE_FILTER_PROFILES = 0x63;
constexpr uint8_t MID_OPTION_FLAGS = 0x48;
constexpr uint8_t MID_OPTION_FLAGS_ACK = 0x49;
constexpr uint32_t OPTION_FLAG_AHS = 0x00000010;
constexpr uint32_t OPTION_FLAG_ICC = 0x00000080;

uint16_t read_u16_be(const uint8_t *bytes)
{
    return (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
}

bool add_option_change(Mti_Serial::OptionChange change, uint32_t flag,
                       uint32_t &set_flags, uint32_t &clear_flags)
{
    switch (change)
    {
    case Mti_Serial::OptionChange::KEEP:
        return true;
    case Mti_Serial::OptionChange::TURN_ON:
        set_flags |= flag;
        return true;
    case Mti_Serial::OptionChange::TURN_OFF:
        clear_flags |= flag;
        return true;
    }

    return false;
}
}

Mti_Serial::Mti_Serial(Stream &serial)
    : Mti_Serial(serial, NULL, NULL)
{
}

Mti_Serial::Mti_Serial(Stream &serial, BulkReadFn bulk_read, void *bulk_read_context)
    : _serial(serial),
      _bulk_read(bulk_read),
      _bulk_read_context(bulk_read_context),
      _parser_state(WAIT_PREAMBLE),
      _payload_index(0),
      _checksum_accumulator(0),
      _last_rx_ms(0),
      _parser_timeout_ms(MTI3_UART_DEFAULT_PARSER_TIMEOUT_MS),
      _current_frame_start_us(0),
      _packet_fifo_head(0),
      _packet_fifo_tail(0),
      _packet_fifo_count(0),
      _has_new_euler(false),
      _has_new_acc(false),
      _has_new_gyro(false),
      _has_new_packet(false),
      _frame_ready(false),
      _acc_convention(ACC_CONVENTION_SENSOR)
{
}

void Mti_Serial::set_bulk_reader(BulkReadFn bulk_read, void *bulk_read_context)
{
    _bulk_read = bulk_read;
    _bulk_read_context = bulk_read_context;
}

void Mti_Serial::invalidate_output_configuration()
{
    _output_configuration = Output_Configuration{};
    _euler = Euler();
    _acc = Acc();
    _gyro = Gyro();

    _has_new_euler = false;
    _has_new_acc = false;
    _has_new_gyro = false;
    _has_new_packet = false;
    clear_packet_fifo();
}

Mti_Serial::Result Mti_Serial::begin(uint32_t timeout_ms)
{
    invalidate_output_configuration();
    _frame_ready = false;

    _acc_convention = ACC_CONVENTION_SENSOR;

    _stats = ParserStats();
    _last_valid_frame = XbusFrame();
    _current_frame_start_us = 0;
    reset_parser();

    Result result = go_to_config(timeout_ms);
    if (result != RESULT_OK)
        return result;

    XbusFrame response;
    Output_Configuration output;
    result = request_config_value(MID_SET_OUTPUT_CONFIGURATION, MID_SET_OUTPUT_CONFIGURATION_ACK,
                                  timeout_ms, &response);
    if (result == RESULT_OK)
        result = decode_output_configuration(response, output);

    return finish_output_configuration(result, output, timeout_ms);
}

void Mti_Serial::reset_parser()
{
    _parser_state = WAIT_PREAMBLE;
    _building_frame = XbusFrame();
    _payload_index = 0;
    _checksum_accumulator = 0;
    _last_rx_ms = millis();
    _current_frame_start_us = 0;
    _stats.parser_resets++;
}

void Mti_Serial::service_parser_timeout()
{
    const uint32_t now = millis();

    if (_parser_state != WAIT_PREAMBLE)
    {
        if ((uint32_t)(now - _last_rx_ms) > _parser_timeout_ms)
        {
            _stats.timeout_count++;
            reset_parser();
        }
    }
}

size_t Mti_Serial::read_transport(uint8_t *buffer, size_t size)
{
    if (!buffer || size == 0)
        return 0;

    if (_bulk_read)
    {
        const size_t bulk_read = _bulk_read(_bulk_read_context, buffer, size);
        if (bulk_read > 0)
            return (bulk_read > size) ? size : bulk_read;
    }

    const int raw = _serial.read();
    if (raw < 0)
        return 0;

    buffer[0] = (uint8_t)raw;
    return 1;
}

void Mti_Serial::poll()
{
    service_parser_timeout();

    uint8_t buffer[MTI3_UART_POLL_BUFFER_SIZE];

    for (;;)
    {
        const int available = _serial.available();
        if (available <= 0)
            break;

        size_t to_read = (size_t)available;
        if (to_read > sizeof(buffer))
            to_read = sizeof(buffer);

        const size_t bytes_read = read_transport(buffer, to_read);
        if (bytes_read == 0)
            break;

        for (size_t i = 0; i < bytes_read; ++i)
        {
            _last_rx_ms = millis();
            _stats.bytes_rx++;

            process_byte(buffer[i]);
        }
    }
}

bool Mti_Serial::poll_until_frame(uint32_t timeout_ms)
{
    return poll_for_frame_since(millis(), timeout_ms);
}

bool Mti_Serial::poll_for_frame_since(uint32_t start_ms, uint32_t timeout_ms)
{
    _frame_ready = false;

    while ((uint32_t)(millis() - start_ms) < timeout_ms)
    {
        const uint32_t now = millis();

        if (_parser_state != WAIT_PREAMBLE)
        {
            if ((uint32_t)(now - _last_rx_ms) > _parser_timeout_ms)
            {
                _stats.timeout_count++;
                reset_parser();
            }
        }

        while (_serial.available() > 0)
        {
            if ((uint32_t)(millis() - start_ms) >= timeout_ms)
                return false;

            const int raw = _serial.read();
            if (raw < 0)
                break;

            const uint32_t received_ms = millis();
            _last_rx_ms = received_ms;
            _stats.bytes_rx++;

            process_byte((uint8_t)raw);

            if (received_ms - start_ms >= timeout_ms)
                return false;

            if (_frame_ready)
                return true;
        }

        delay(1);
    }

    return false;
}

void Mti_Serial::process_byte(uint8_t b)
{
    switch (_parser_state)
    {
    case WAIT_PREAMBLE:
        if (b == XBUS_PREAMBLE)
        {
            _current_frame_start_us = now_us();
            _building_frame = XbusFrame();
            _building_frame.rx_start_us = _current_frame_start_us;
            _parser_state = WAIT_BID;
        }
        break;

    case WAIT_BID:
        if (b == XBUS_BID)
        {
            _checksum_accumulator = b;
            _parser_state = WAIT_MID;
        }
        else if (b == XBUS_PREAMBLE)
        {
            _stats.resync_count++;
            _current_frame_start_us = now_us();
            _building_frame = XbusFrame();
            _building_frame.rx_start_us = _current_frame_start_us;
            _parser_state = WAIT_BID;
        }
        else
        {
            _stats.resync_count++;
            _parser_state = WAIT_PREAMBLE;
        }
        break;

    case WAIT_MID:
        _building_frame.mid = b;
        _checksum_accumulator += b;
        _parser_state = WAIT_LEN;
        break;

    case WAIT_LEN:
        _building_frame.len = b;
        _checksum_accumulator += b;
        _payload_index = 0;

        if (_building_frame.len == 0)
        {
            _parser_state = WAIT_CHECKSUM;
        }
        else
        {
            _parser_state = WAIT_PAYLOAD;
        }
        break;

    case WAIT_PAYLOAD:
        if (_payload_index >= sizeof(_building_frame.payload))
        {
            _stats.frames_bad_length++;
            reset_parser();
            return;
        }

        _building_frame.payload[_payload_index++] = b;
        _checksum_accumulator += b;

        if (_payload_index >= _building_frame.len)
        {
            _parser_state = WAIT_CHECKSUM;
        }
        break;

    case WAIT_CHECKSUM:
    {
        _building_frame.checksum = b;
        _building_frame.rx_ms = millis();
        _building_frame.rx_complete_us = now_us();
        if (_building_frame.rx_start_us == 0)
            _building_frame.rx_start_us = _building_frame.rx_complete_us;

        const uint8_t expected = (uint8_t)(0x100 - (_checksum_accumulator & 0xFF));

        if (_building_frame.checksum == expected)
        {
            _building_frame.valid = true;
            _stats.frames_ok++;
            _stats.frame_counter++;
            _stats.last_mid = _building_frame.mid;

            on_frame_ready(_building_frame);
        }
        else
        {
            _stats.frames_bad_checksum++;
        }

        reset_parser();
        break;
    }

    default:
        reset_parser();
        break;
    }
}

void Mti_Serial::on_frame_ready(const XbusFrame &frame)
{
    _last_valid_frame = frame;
    _has_new_packet = true;
    _frame_ready = true;

#if MTI3_UART_ENABLE_FRAME_DEBUG
    debug_print_frame(frame);
#endif

    if (frame.mid == MID_MT_DATA2)
    {
        decode_mtdata2(frame);

#if MTI3_UART_ENABLE_FRAME_DEBUG
        debug_print_decoded_values();
#endif
    }
    else if (frame.mid == MID_ERROR)
    {
        if (frame.len >= 1)
        {
            _stats.last_error_code = frame.payload[0];
        }
    }
}

void Mti_Serial::decode_mtdata2(const XbusFrame &frame)
{
    if (!has_output_configuration())
        return;

    size_t index = 0;
    const uint32_t now = millis();
    Packet packet;

    packet.timestamp_us = (frame.rx_start_us != 0) ? frame.rx_start_us : frame.rx_complete_us;
    packet.completed_us = frame.rx_complete_us;
    packet.frame_counter = _stats.frame_counter;

    while ((index + 3U) <= frame.len)
    {
        const uint8_t data_id_hi = frame.payload[index++];
        const uint8_t data_id_lo = frame.payload[index++];
        const uint8_t data_len = frame.payload[index++];

        if ((index + data_len) > frame.len)
        {
            _stats.frames_bad_length++;
            return;
        }

        const uint16_t data_id = ((uint16_t)data_id_hi << 8) | data_id_lo;
        const uint8_t *data = &frame.payload[index];

        switch (data_id)
        {
        case XDI_EULER_ANGLES_BASE:
        case XDI_EULER_ANGLES_BASE | COORD_NED:
        case XDI_EULER_ANGLES_BASE | COORD_NWU:
        {
            if (_output_configuration.euler.matches(data_id) && data_len == 12)
            {
                float roll = 0.0f;
                float pitch = 0.0f;
                float yaw = 0.0f;

                if (decode_float_triplet_be(data, data_len, roll, pitch, yaw))
                {
                    packet.euler.roll = roll;
                    packet.euler.pitch = pitch;
                    packet.euler.yaw = yaw;
                    packet.euler.valid = true;
                    packet.euler.updated_ms = now;

                    _euler = packet.euler;
                    _has_new_euler = true;
                }
            }
            break;
        }

        case XDI_ACCELERATION_BASE:
        {
            if (_output_configuration.acceleration.matches(data_id) && data_len == 12)
            {
                float x = 0.0f;
                float y = 0.0f;
                float z = 0.0f;

                if (decode_float_triplet_be(data, data_len, x, y, z))
                {
                    packet.acc.x = x;
                    packet.acc.y = y;
                    packet.acc.z = z;
                    packet.acc.valid = true;
                    packet.acc.updated_ms = now;

                    _acc = packet.acc;
                    _has_new_acc = true;
                }
            }
            break;
        }

        case XDI_RATE_OF_TURN_BASE:
        {
            if (_output_configuration.rate_of_turn.matches(data_id) && data_len == 12)
            {
                float x = 0.0f;
                float y = 0.0f;
                float z = 0.0f;

                if (decode_float_triplet_be(data, data_len, x, y, z))
                {
                    packet.gyro.x = x;
                    packet.gyro.y = y;
                    packet.gyro.z = z;
                    packet.gyro.valid = true;
                    packet.gyro.updated_ms = now;

                    _gyro = packet.gyro;
                    _has_new_gyro = true;
                }
            }
            break;
        }

        default:
            break;
        }

        index += data_len;
    }

    packet.valid = packet.euler.valid || packet.acc.valid || packet.gyro.valid;
    if (packet.valid)
        push_packet(packet);
}

void Mti_Serial::push_packet(const Packet &packet)
{
    if (_packet_fifo_count >= MTI3_UART_PACKET_FIFO_SIZE)
    {
        _packet_fifo_tail = (_packet_fifo_tail + 1U) % MTI3_UART_PACKET_FIFO_SIZE;
        _packet_fifo_count--;
        _stats.packet_fifo_overflow++;
    }

    _packet_fifo[_packet_fifo_head] = packet;
    _packet_fifo_head = (_packet_fifo_head + 1U) % MTI3_UART_PACKET_FIFO_SIZE;
    _packet_fifo_count++;
    _stats.packets_queued++;

    if (_packet_fifo_count > _stats.packet_fifo_depth_max)
        _stats.packet_fifo_depth_max = (uint32_t)_packet_fifo_count;
}

bool Mti_Serial::decode_float_be(const uint8_t *src, float &out) const
{
    if (!src)
        return false;

    uint8_t tmp[4];
    tmp[0] = src[3];
    tmp[1] = src[2];
    tmp[2] = src[1];
    tmp[3] = src[0];

    memcpy(&out, tmp, sizeof(float));
    return true;
}

bool Mti_Serial::decode_float_triplet_be(const uint8_t *src, size_t len,
                                       float &a, float &b, float &c) const
{
    if (!src || len != 12)
        return false;

    return decode_float_be(src + 0, a) &&
           decode_float_be(src + 4, b) &&
           decode_float_be(src + 8, c) &&
           std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

bool Mti_Serial::validate_output_hz(uint16_t hz) const
{
    return (hz > 0U) && (hz <= MTI3_UART_MAX_OUTPUT_HZ);
}

Mti_Serial::Result Mti_Serial::send_raw_command(const uint8_t *cmd, size_t len)
{
    if (!cmd || len == 0)
        return RESULT_INVALID_ARG;

    const size_t written = _serial.write(cmd, len);
    if (written != len)
        return RESULT_PROTOCOL_ERROR;

    _serial.flush();
    return RESULT_OK;
}

Mti_Serial::Result Mti_Serial::wait_for_mid(uint8_t expected_mid, uint32_t timeout_ms, XbusFrame *out_frame)
{
    const uint32_t start_ms = millis();

    while (poll_for_frame_since(start_ms, timeout_ms))
    {
        _frame_ready = false;

        if (_last_valid_frame.mid == expected_mid)
        {
            if (out_frame)
                *out_frame = _last_valid_frame;
            return RESULT_OK;
        }

        if (_last_valid_frame.mid == MID_ERROR)
        {
            if (out_frame)
                *out_frame = _last_valid_frame;
            return RESULT_DEVICE_ERROR;
        }

        // frame valido ma non quello atteso: ignoralo e continua
    }

    _stats.timeout_count++;
    return RESULT_TIMEOUT;
}

Mti_Serial::Result Mti_Serial::send_command_and_wait_ack(const uint8_t *cmd, size_t len,
                                                     uint8_t expected_mid, uint32_t timeout_ms,
                                                     XbusFrame *out_frame)
{
    discard_input();
    reset_parser();

    const Result tx = send_raw_command(cmd, len);
    if (tx != RESULT_OK)
        return tx;

    return wait_for_mid(expected_mid, timeout_ms, out_frame);
}

Mti_Serial::Result Mti_Serial::go_to_config(uint32_t timeout_ms)
{
    static const uint8_t cmd[] = {
        XBUS_PREAMBLE, XBUS_BID, MID_GO_TO_CONFIG, 0x00, 0xD1};

    return send_command_and_wait_ack(cmd, sizeof(cmd), MID_GO_TO_CONFIG_ACK, timeout_ms);
}

Mti_Serial::Result Mti_Serial::go_to_measurement(uint32_t timeout_ms)
{
    static const uint8_t cmd[] = {
        XBUS_PREAMBLE, XBUS_BID, MID_GO_TO_MEASUREMENT, 0x00, 0xF1};

    return send_command_and_wait_ack(cmd, sizeof(cmd), MID_GO_TO_MEASUREMENT_ACK, timeout_ms);
}

Mti_Serial::Result Mti_Serial::set_alignment_rotation_in_config(
    uint8_t frame,
    float q0, float q1, float q2, float q3,
    uint32_t timeout_ms)
{
    if (frame > 1)
        return RESULT_INVALID_ARG;

    static const size_t CMD_LEN = 22;
    uint8_t cmd[CMD_LEN];

    cmd[0] = XBUS_PREAMBLE;
    cmd[1] = XBUS_BID;
    cmd[2] = 0xEC; // SetAlignmentRotation
    cmd[3] = 0x11; // payload len = 17

    cmd[4] = frame;

    float_to_be(q0, &cmd[5]);
    float_to_be(q1, &cmd[9]);
    float_to_be(q2, &cmd[13]);
    float_to_be(q3, &cmd[17]);

    cmd[21] = compute_checksum(XBUS_BID, cmd[2], cmd[3], &cmd[4]);

    return send_command_and_wait_ack(cmd, CMD_LEN, 0xED, timeout_ms);
}

Mti_Serial::Result Mti_Serial::build_output_configuration_command(uint16_t hz, CoordinateSystem coord,
                                                              uint8_t *out_cmd, size_t out_size, size_t &out_len) const
{
    if (!out_cmd)
        return RESULT_INVALID_ARG;

    if (!validate_output_hz(hz) || (coord != COORD_ENU && coord != COORD_NED && coord != COORD_NWU))
        return RESULT_INVALID_ARG;

    // 3 entry * 4 byte = 12 payload bytes
    // header(4) + payload(12) + checksum(1) = 17
    if (out_size < 17U)
        return RESULT_INVALID_ARG;

    const uint16_t euler_id = (uint16_t)(XDI_EULER_ANGLES_BASE | (uint16_t)coord);

    // Dal datasheet questi sono sensor-fixed
    const uint16_t acc_id = XDI_ACCELERATION_BASE;
    const uint16_t gyro_id = XDI_RATE_OF_TURN_BASE;

    out_cmd[0] = XBUS_PREAMBLE;
    out_cmd[1] = XBUS_BID;
    out_cmd[2] = MID_SET_OUTPUT_CONFIGURATION;
    out_cmd[3] = 0x0C;

    // Euler
    out_cmd[4] = (uint8_t)((euler_id >> 8) & 0xFF);
    out_cmd[5] = (uint8_t)(euler_id & 0xFF);
    out_cmd[6] = (uint8_t)((hz >> 8) & 0xFF);
    out_cmd[7] = (uint8_t)(hz & 0xFF);

    // Acc
    out_cmd[8] = (uint8_t)((acc_id >> 8) & 0xFF);
    out_cmd[9] = (uint8_t)(acc_id & 0xFF);
    out_cmd[10] = (uint8_t)((hz >> 8) & 0xFF);
    out_cmd[11] = (uint8_t)(hz & 0xFF);

    // Gyro
    out_cmd[12] = (uint8_t)((gyro_id >> 8) & 0xFF);
    out_cmd[13] = (uint8_t)(gyro_id & 0xFF);
    out_cmd[14] = (uint8_t)((hz >> 8) & 0xFF);
    out_cmd[15] = (uint8_t)(hz & 0xFF);

    out_cmd[16] = compute_checksum(XBUS_BID,
                                   MID_SET_OUTPUT_CONFIGURATION,
                                   0x0C,
                                   &out_cmd[4]);

    out_len = 17U;
    return RESULT_OK;
}

void Mti_Serial::Output_Channel::add(uint16_t id, uint16_t frequency)
{
    if (data_id == 0)
    {
        data_id = id;
        hz = frequency;
    }
    else if (data_id != id || hz != frequency)
    {
        ambiguous = true;
    }
}

Mti_Serial::Result Mti_Serial::decode_output_configuration(const XbusFrame &frame, Output_Configuration &output)
{
    if (frame.len % OUTPUT_ENTRY_SIZE != 0 || frame.len / OUTPUT_ENTRY_SIZE > MAX_OUTPUT_ENTRIES)
        return RESULT_BAD_ACK;

    Output_Configuration parsed;
    for (size_t offset = 0; offset < frame.len; offset += OUTPUT_ENTRY_SIZE)
    {
        const uint16_t data_id = read_u16_be(&frame.payload[offset]);
        const uint16_t hz = read_u16_be(&frame.payload[offset + 2]);

        switch (data_id)
        {
        case XDI_EULER_ANGLES_BASE:
        case XDI_EULER_ANGLES_BASE | COORD_NED:
        case XDI_EULER_ANGLES_BASE | COORD_NWU:
            parsed.euler.add(data_id, hz);
            break;
        case XDI_ACCELERATION_BASE:
            parsed.acceleration.add(data_id, hz);
            break;
        case XDI_RATE_OF_TURN_BASE:
            parsed.rate_of_turn.add(data_id, hz);
            break;
        default:
            break;
        }
    }

    parsed.valid = true;
    output = parsed;
    return RESULT_OK;
}

Mti_Serial::Result Mti_Serial::finish_output_configuration(Result result, const Output_Configuration &output,
                                                        uint32_t timeout_ms)
{
    // Try to resume measurement even when the configuration exchange failed.
    const Result measurement = go_to_measurement(timeout_ms);
    if (result != RESULT_OK)
        return result;
    if (measurement == RESULT_OK)
        _output_configuration = output;
    return measurement;
}

Mti_Serial::Result Mti_Serial::configure_output(uint16_t hz, CoordinateSystem coord, uint32_t timeout_ms)
{
    uint8_t cmd[17];
    size_t cmd_len = 0;
    Result result = build_output_configuration_command(hz, coord, cmd, sizeof(cmd), cmd_len);
    if (result != RESULT_OK)
        return result;

    invalidate_output_configuration();
    result = go_to_config(timeout_ms);
    if (result != RESULT_OK)
        return result;

    XbusFrame response;
    Output_Configuration output;
    result = send_command_and_wait_ack(cmd, cmd_len, MID_SET_OUTPUT_CONFIGURATION_ACK, timeout_ms, &response);
    if (result == RESULT_OK)
        result = decode_output_configuration(response, output);
    if (result == RESULT_OK &&
        (!output.euler.matches(XDI_EULER_ANGLES_BASE | coord) || output.euler.hz != hz ||
         !output.acceleration.matches(XDI_ACCELERATION_BASE) || output.acceleration.hz != hz ||
         !output.rate_of_turn.matches(XDI_RATE_OF_TURN_BASE) || output.rate_of_turn.hz != hz))
        result = RESULT_BAD_ACK;

    return finish_output_configuration(result, output, timeout_ms);
}

Mti_Serial::Result Mti_Serial::set_alignment_rotation(
    uint8_t frame,
    float q0, float q1, float q2, float q3,
    uint32_t timeout_ms)
{
    Result r = go_to_config(timeout_ms);
    if (r != RESULT_OK)
        return r;

    r = set_alignment_rotation_in_config(frame, q0, q1, q2, q3, timeout_ms);
    if (r != RESULT_OK)
        return r;

    return go_to_measurement(timeout_ms);
}

Mti_Serial::Result Mti_Serial::set_aircraft_alignment(uint32_t timeout_ms)
{
    const float q0 = 0.0f;
    const float q1 = -0.70710677f;
    const float q2 = -0.70710677f;
    const float q3 = 0.0f;

    Result r = go_to_config(timeout_ms);
    if (r != RESULT_OK)
        return r;

    r = set_alignment_rotation_in_config(1, q0, q1, q2, q3, timeout_ms); // RotSensor
    if (r != RESULT_OK)
        return r;

    r = set_alignment_rotation_in_config(0, q0, q1, q2, q3, timeout_ms); // RotLocal
    if (r != RESULT_OK)
        return r;

    return go_to_measurement(timeout_ms);
}

Mti_Serial::Result Mti_Serial::reset_alignment(uint32_t timeout_ms)
{
    Result r;

    r = set_alignment_rotation(1, 1.0f, 0.0f, 0.0f, 0.0f, timeout_ms);
    if (r != RESULT_OK)
        return r;

    r = set_alignment_rotation(0, 1.0f, 0.0f, 0.0f, 0.0f, timeout_ms);
    if (r != RESULT_OK)
        return r;

    return RESULT_OK;
}

Mti_Serial::FilterProfile Mti_Serial::filter_profile_from_id(uint8_t id)
{
    switch (id)
    {
    case FILTER_PROFILE_GENERAL:
    case FILTER_PROFILE_HIGH_MAG_DEP:
    case FILTER_PROFILE_DYNAMIC:
    case FILTER_PROFILE_NORTH_REFERENCE:
    case FILTER_PROFILE_VRU_GENERAL:
        return static_cast<FilterProfile>(id);
    default:
        return FILTER_PROFILE_UNDEFINED;
    }
}

Mti_Serial::Result Mti_Serial::set_filter_profile(FilterProfile profile, uint32_t timeout_ms)
{
    if (filter_profile_from_id(static_cast<uint8_t>(profile)) == FILTER_PROFILE_UNDEFINED)
        return RESULT_INVALID_ARG;

    Result r = go_to_config(timeout_ms);
    if (r != RESULT_OK)
        return r;

    r = set_filter_profile_in_config(profile, timeout_ms);
    if (r != RESULT_OK)
        return r;

    return go_to_measurement(timeout_ms);
}

Mti_Serial::Result Mti_Serial::set_filter_profile_in_config(FilterProfile profile, uint32_t timeout_ms)
{
    if (filter_profile_from_id(static_cast<uint8_t>(profile)) == FILTER_PROFILE_UNDEFINED)
        return RESULT_INVALID_ARG;

    uint8_t cmd[7];

    cmd[0] = XBUS_PREAMBLE;
    cmd[1] = XBUS_BID;
    cmd[2] = MID_SET_FILTER_PROFILE;
    cmd[3] = 0x02;             // payload length
    cmd[4] = 0x00;             // MSB
    cmd[5] = (uint8_t)profile; // LSB
    cmd[6] = compute_checksum(XBUS_BID, cmd[2], cmd[3], &cmd[4]);

    return send_command_and_wait_ack(cmd, sizeof(cmd), MID_SET_FILTER_PROFILE_ACK, timeout_ms);
}

Mti_Serial::Result Mti_Serial::set_general_filter_profile(uint32_t timeout_ms)
{
    return set_filter_profile(FILTER_PROFILE_GENERAL, timeout_ms);
}

Mti_Serial::Result Mti_Serial::request_config_value(uint8_t mid, uint8_t expected_mid, uint32_t timeout_ms,
                                                  XbusFrame *out_frame)
{
    const uint8_t cmd[] = {XBUS_PREAMBLE, XBUS_BID, mid, 0, compute_checksum(XBUS_BID, mid, 0, NULL)};
    return send_command_and_wait_ack(cmd, sizeof(cmd), expected_mid, timeout_ms, out_frame);
}

Mti_Serial::Result Mti_Serial::read_filter_profile_in_config(FilterProfileInfo &profile, uint32_t timeout_ms)
{
    // The request and setter share the MID; a read uses an empty payload.
    const Result r = request_config_value(MID_SET_FILTER_PROFILE, MID_SET_FILTER_PROFILE_ACK, timeout_ms);
    if (r != RESULT_OK)
        return r;

    if (_last_valid_frame.len != 2)
        return RESULT_BAD_ACK;

    profile.id = _last_valid_frame.payload[1];
    profile.version = _last_valid_frame.payload[0];
    return RESULT_OK;
}

Mti_Serial::Result Mti_Serial::read_available_filter_profiles_in_config(FilterProfileList &profiles, uint32_t timeout_ms)
{
    const Result r = request_config_value(MID_REQ_AVAILABLE_FILTER_PROFILES, MID_AVAILABLE_FILTER_PROFILES, timeout_ms);
    if (r != RESULT_OK)
        return r;

    constexpr size_t ENTRY_SIZE = 2 + FilterProfileList::LABEL_SIZE;
    const size_t len = _last_valid_frame.len;
    if (len == 0 || len % ENTRY_SIZE != 0 || len / ENTRY_SIZE > FilterProfileList::MAX_ENTRIES)
        return RESULT_BAD_ACK;

    FilterProfileList decoded = {};
    for (size_t offset = 0; offset < len; offset += ENTRY_SIZE)
    {
        const uint8_t *entry = &_last_valid_frame.payload[offset];
        if (entry[0] == 0)
            continue;

        FilterProfileList::Entry &out = decoded.entries[decoded.count++];
        out.profile.id = entry[0];
        out.profile.version = entry[1];

        size_t label_len = FilterProfileList::LABEL_SIZE;
        while (label_len > 0 && entry[2 + label_len - 1] == ' ')
            --label_len;

        memcpy(out.label, entry + 2, label_len);
        out.label[label_len] = '\0';
    }

    profiles = decoded;
    return RESULT_OK;
}

Mti_Serial::Result Mti_Serial::read_option_flags_in_config(OptionFlags &flags, uint32_t timeout_ms)
{
    const Result r = request_config_value(MID_OPTION_FLAGS, MID_OPTION_FLAGS_ACK, timeout_ms);
    if (r != RESULT_OK)
        return r;

    if (_last_valid_frame.len != sizeof(uint32_t))
        return RESULT_BAD_ACK;

    uint32_t value = 0;
    for (size_t i = 0; i < sizeof(value); ++i)
        value = (value << 8) | _last_valid_frame.payload[i];

    flags.ahs_enabled = (value & OPTION_FLAG_AHS) != 0;
    flags.icc_enabled = (value & OPTION_FLAG_ICC) != 0;
    return RESULT_OK;
}

Mti_Serial::Result Mti_Serial::update_option_flags_in_config(OptionChange ahs, OptionChange icc, uint32_t timeout_ms)
{
    uint32_t set_flags = 0;
    uint32_t clear_flags = 0;
    if (!add_option_change(ahs, OPTION_FLAG_AHS, set_flags, clear_flags) ||
        !add_option_change(icc, OPTION_FLAG_ICC, set_flags, clear_flags))
        return RESULT_INVALID_ARG;

    if ((set_flags | clear_flags) == 0)
        return RESULT_OK;

    uint8_t cmd[13] = {XBUS_PREAMBLE, XBUS_BID, MID_OPTION_FLAGS, 8};
    for (size_t i = 0; i < 4; ++i)
    {
        const size_t shift = (3 - i) * 8;
        cmd[4 + i] = (uint8_t)(set_flags >> shift);
        cmd[8 + i] = (uint8_t)(clear_flags >> shift);
    }
    cmd[12] = compute_checksum(XBUS_BID, cmd[2], cmd[3], cmd + 4);

    return send_command_and_wait_ack(cmd, sizeof(cmd), MID_OPTION_FLAGS_ACK, timeout_ms);
}

const Mti_Serial::Euler &Mti_Serial::get_euler() const { return _euler; }

Mti_Serial::Acc Mti_Serial::get_raw_acc() const { return _acc; }

Mti_Serial::Acc Mti_Serial::get_acc() const
{
    Acc out = _acc;

    if (_acc_convention == ACC_CONVENTION_INVERTED)
    {
        out.x = -out.x;
        out.y = -out.y;
        out.z = -out.z;
    }

    return out;
}

void Mti_Serial::set_acceleration_convention(AccelerationConvention convention) { _acc_convention = convention; }

Mti_Serial::AccelerationConvention Mti_Serial::get_acceleration_convention() const { return _acc_convention; }

const Mti_Serial::Gyro &Mti_Serial::get_gyro() const { return _gyro; }

bool Mti_Serial::has_new_euler() const { return _has_new_euler; }
bool Mti_Serial::has_new_acc() const { return _has_new_acc; }
bool Mti_Serial::has_new_gyro() const { return _has_new_gyro; }

bool Mti_Serial::has_new_packet() const { return _has_new_packet; }
bool Mti_Serial::has_decoded_packet() const { return _packet_fifo_count > 0; }
size_t Mti_Serial::available_packets() const { return _packet_fifo_count; }

bool Mti_Serial::pop_packet(Packet &packet)
{
    if (_packet_fifo_count == 0)
        return false;

    packet = _packet_fifo[_packet_fifo_tail];
    _packet_fifo_tail = (_packet_fifo_tail + 1U) % MTI3_UART_PACKET_FIFO_SIZE;
    _packet_fifo_count--;
    _stats.packets_popped++;

    if (packet.acc.valid && (_acc_convention == ACC_CONVENTION_INVERTED))
    {
        packet.acc.x = -packet.acc.x;
        packet.acc.y = -packet.acc.y;
        packet.acc.z = -packet.acc.z;
    }

    return true;
}

void Mti_Serial::clear_new_euler_flag() { _has_new_euler = false; }
void Mti_Serial::clear_new_acc_flag() { _has_new_acc = false; }

void Mti_Serial::clear_new_gyro_flag() { _has_new_gyro = false; }

void Mti_Serial::clear_new_packet_flag() { _has_new_packet = false; }

void Mti_Serial::clear_packet_fifo()
{
    _packet_fifo_head = 0;
    _packet_fifo_tail = 0;
    _packet_fifo_count = 0;
}

bool Mti_Serial::has_output_configuration() const { return _output_configuration.valid; }

Mti_Serial::CoordinateSystem Mti_Serial::get_coordinate_system() const
{
    if (!has_output_configuration() || !_output_configuration.euler.enabled())
        return COORD_UNDEFINED;

    return static_cast<CoordinateSystem>(_output_configuration.euler.data_id & (COORD_NED | COORD_NWU));
}

uint16_t Mti_Serial::get_output_hz() const
{
    if (!has_output_configuration())
        return 0;

    uint16_t common_hz = 0;
    const Output_Channel channels[] = {
        _output_configuration.euler, _output_configuration.acceleration, _output_configuration.rate_of_turn};
    for (const Output_Channel &channel : channels)
    {
        if (!channel.enabled())
            continue;
        if (channel.hz == 0 || channel.hz == 0xFFFF || (common_hz != 0 && channel.hz != common_hz))
            return 0;
        common_hz = channel.hz;
    }
    return common_hz;
}

const Mti_Serial::XbusFrame &Mti_Serial::get_last_valid_frame() const { return _last_valid_frame; }

const Mti_Serial::ParserStats &Mti_Serial::get_stats() const { return _stats; }

void Mti_Serial::set_parser_timeout_ms(uint32_t timeout_ms) { _parser_timeout_ms = timeout_ms; }

uint32_t Mti_Serial::get_parser_timeout_ms() const { return _parser_timeout_ms; }

void Mti_Serial::discard_input()
{
    const uint32_t start_ms = millis();
    size_t discarded = 0;
    uint8_t buffer[MTI3_UART_POLL_BUFFER_SIZE];

    while ((discarded < MTI3_UART_DISCARD_INPUT_MAX_BYTES) &&
           ((uint32_t)(millis() - start_ms) < MTI3_UART_DISCARD_INPUT_TIMEOUT_MS))
    {
        const int available = _serial.available();
        if (available <= 0)
            break;

        size_t to_read = (size_t)available;
        const size_t remaining_budget = MTI3_UART_DISCARD_INPUT_MAX_BYTES - discarded;

        if (to_read > sizeof(buffer))
            to_read = sizeof(buffer);

        if (to_read > remaining_budget)
            to_read = remaining_budget;

        const size_t bytes_read = read_transport(buffer, to_read);
        if (bytes_read == 0)
            break;

        discarded += bytes_read;
        yield();
    }

    clear_packet_fifo();
}

uint8_t Mti_Serial::compute_checksum(uint8_t bid, uint8_t mid, uint8_t len, const uint8_t *payload)
{
    uint16_t sum = 0;
    sum += bid;
    sum += mid;
    sum += len;

    for (uint8_t i = 0; i < len; ++i)
    {
        sum += payload[i];
    }

    return (uint8_t)(0x100 - (sum & 0xFF));
}

uint64_t Mti_Serial::now_us()
{
#if defined(ARDUINO_ARCH_ESP32)
    return (uint64_t)esp_timer_get_time();
#else
    return (uint64_t)micros();
#endif
}

#if MTI3_UART_ENABLE_FRAME_DEBUG
void Mti_Serial::debug_print_frame(const XbusFrame &frame) const
{
    Serial.print(F("[MTI] Frame OK | MID=0x"));
    if (frame.mid < 16)
        Serial.print('0');
    Serial.print(frame.mid, HEX);
    Serial.print(F(" LEN="));
    Serial.print(frame.len);
    Serial.print(F(" DATA="));

    for (uint8_t i = 0; i < frame.len; ++i)
    {
        if (frame.payload[i] < 16)
            Serial.print('0');
        Serial.print(frame.payload[i], HEX);
        Serial.print(' ');
    }

    Serial.println();
}

void Mti_Serial::debug_print_decoded_values() const
{
    if (_euler.valid)
    {
        Serial.print(F("[MTI] Euler  -> roll="));
        Serial.print(_euler.roll, 6);
        Serial.print(F(" pitch="));
        Serial.print(_euler.pitch, 6);
        Serial.print(F(" yaw="));
        Serial.println(_euler.yaw, 6);
    }

    if (_acc.valid)
    {
        Serial.print(F("[MTI] Acc    -> x=   "));
        Serial.print(_acc.x, 6);
        Serial.print(F(" y=   "));
        Serial.print(_acc.y, 6);
        Serial.print(F(" z=   "));
        Serial.println(_acc.z, 6);
    }

    if (_gyro.valid)
    {
        Serial.print(F("[MTI] Gyro   -> x=   "));
        Serial.print(_gyro.x, 6);
        Serial.print(F(" y=   "));
        Serial.print(_gyro.y, 6);
        Serial.print(F(" z=   "));
        Serial.println(_gyro.z, 6);
    }
}
#endif
