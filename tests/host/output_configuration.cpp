#include "Mti_Serial.h"

#include <cassert>
#include <deque>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

static uint32_t now_ms = 1;
static unsigned clock_reads_before_jump = 0;
static uint32_t clock_jump_ms = 0;
uint32_t millis()
{
    const uint32_t now = now_ms;
    if (clock_reads_before_jump != 0 && --clock_reads_before_jump == 0)
        now_ms += clock_jump_ms;
    return now;
}
uint32_t micros() { return now_ms * 1000; }
void delay(uint32_t ms) { now_ms += ms; }
void yield() { delay(1); }

namespace
{
using Bytes = std::vector<uint8_t>;

constexpr uint16_t EULER_ENU = 0x2030;
constexpr uint16_t EULER_NED = 0x2034;
constexpr uint16_t EULER_NWU = 0x2038;
constexpr uint16_t ACCELERATION = 0x4020;
constexpr uint16_t RATE_OF_TURN = 0x8020;

Bytes frame(uint8_t mid, const Bytes &payload = {})
{
    assert(payload.size() < 255);
    Bytes bytes{0xFA, 0xFF, mid, static_cast<uint8_t>(payload.size())};
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    uint8_t checksum = 0;
    for (size_t i = 1; i < bytes.size(); ++i)
        checksum -= bytes[i];
    bytes.push_back(checksum);
    return bytes;
}

void append_u16(Bytes &bytes, uint16_t value)
{
    bytes.push_back(static_cast<uint8_t>(value >> 8));
    bytes.push_back(static_cast<uint8_t>(value));
}

Bytes output(std::initializer_list<std::pair<uint16_t, uint16_t>> entries)
{
    Bytes bytes;
    for (const auto &entry : entries)
    {
        append_u16(bytes, entry.first);
        append_u16(bytes, entry.second);
    }
    return bytes;
}

void append_measurement(Bytes &payload, uint16_t id, const Bytes &data)
{
    append_u16(payload, id);
    payload.push_back(static_cast<uint8_t>(data.size()));
    payload.insert(payload.end(), data.begin(), data.end());
}

Bytes measurements(std::initializer_list<uint16_t> ids)
{
    const Bytes floats{0x3F, 0xC0, 0, 0, 0xC0, 0, 0, 0, 0x3E, 0x80, 0, 0};
    const Bytes fixed{0, 0x18, 0, 0, 0, 0x08, 0, 0, 0, 0x04, 0, 0};
    Bytes bytes;
    for (const uint16_t id : ids)
        append_measurement(bytes, id, (id & 0x3) == 1 ? fixed : floats);
    return frame(0x36, bytes);
}

class Scripted_Stream : public Stream
{
public:
    void expect(uint8_t mid, const Bytes &payload, const Bytes &response)
    {
        _commands.emplace_back(frame(mid, payload), response);
    }

    void expect_begin(const Bytes &response)
    {
        expect(0x30, {}, frame(0x31));
        expect(0xC0, {}, frame(0xC1, response));
        expect(0x10, {}, frame(0x11));
    }

    void expect_configure(uint16_t hz, uint16_t euler, const Bytes &response, bool measurement_ack = true)
    {
        expect(0x30, {}, frame(0x31));
        expect(0xC0, output({{euler, hz}, {ACCELERATION, hz}, {RATE_OF_TURN, hz}}), frame(0xC1, response));
        expect(0x10, {}, measurement_ack ? frame(0x11) : Bytes{});
    }

    void inject(const Bytes &bytes)
    {
        _reads.insert(_reads.end(), bytes.begin(), bytes.end());
    }

    void inject_after(uint32_t delay_ms, const Bytes &bytes)
    {
        _scheduled.emplace_back((now_ms - _start_ms) + delay_ms, bytes);
    }

    void verify_complete() const { assert(_commands.empty()); }
    int available() override
    {
        while (!_scheduled.empty() && now_ms - _start_ms >= _scheduled.front().first)
        {
            inject(_scheduled.front().second);
            _scheduled.pop_front();
        }
        return static_cast<int>(_reads.size());
    }

    int read() override
    {
        if (_reads.empty())
            return -1;
        const int byte = _reads.front();
        _reads.pop_front();
        return byte;
    }

    size_t write(const uint8_t *bytes, size_t size) override
    {
        assert(!_commands.empty());
        assert(_commands.front().first == Bytes(bytes, bytes + size));
        inject(_commands.front().second);
        _commands.pop_front();
        return size;
    }

    void flush() override {}

private:
    const uint32_t _start_ms = now_ms;
    std::deque<std::pair<Bytes, Bytes>> _commands;
    std::deque<std::pair<uint32_t, Bytes>> _scheduled;
    std::deque<uint8_t> _reads;
};

void assert_unknown_output(Mti_Serial &mti)
{
    assert(!mti.has_output_configuration());
    assert(mti.get_coordinate_system() == Mti_Serial::COORD_UNDEFINED);
    assert(mti.get_output_hz() == 0);
    assert(!mti.has_decoded_packet());
    assert(!mti.get_euler().valid);
    assert(!mti.get_raw_acc().valid);
    assert(!mti.get_gyro().valid);
}

void test_read_and_decode(uint16_t euler, Mti_Serial::CoordinateSystem coord)
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    assert_unknown_output(mti);
    stream.inject(measurements({euler, ACCELERATION}));
    mti.poll();
    assert_unknown_output(mti);

    stream.expect_begin(output({{RATE_OF_TURN, 10}, {euler, 10}, {ACCELERATION, 10}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);
    stream.verify_complete();
    assert(mti.has_output_configuration());
    assert(mti.get_coordinate_system() == coord);
    assert(mti.get_output_hz() == 10);

    stream.inject(measurements({euler, ACCELERATION, RATE_OF_TURN}));
    mti.poll();
    Mti_Serial::Packet packet;
    assert(mti.pop_packet(packet));
    assert(packet.euler.valid && packet.euler.roll == 1.5f && packet.euler.pitch == -2.f && packet.euler.yaw == 0.25f);
    assert(packet.acc.valid && packet.acc.x == 1.5f && packet.acc.y == -2.f && packet.acc.z == 0.25f);
    assert(packet.gyro.valid && packet.gyro.x == 1.5f && packet.gyro.y == -2.f && packet.gyro.z == 0.25f);
}

void test_skip_unexpected_blocks()
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect_begin(output({{EULER_NED, 10}, {ACCELERATION, 10}, {RATE_OF_TURN, 10}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);

    stream.inject(measurements({EULER_ENU, EULER_NED | 1, ACCELERATION | 1, RATE_OF_TURN | 1}));
    mti.poll();
    assert(!mti.has_new_euler() && !mti.has_new_acc() && !mti.has_new_gyro());
    assert(!mti.has_decoded_packet());

    stream.inject(measurements({EULER_NWU, EULER_NED | 1, ACCELERATION}));
    mti.poll();
    Mti_Serial::Packet packet;
    assert(mti.pop_packet(packet));
    assert(!packet.euler.valid && packet.acc.valid && !packet.gyro.valid);
    assert(!mti.get_euler().valid && !mti.has_new_euler());
    stream.verify_complete();
}

void check_bad_measurement_frame_recovery(const Bytes &invalid, uint32_t bad_checksums, uint32_t bad_lengths)
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect_begin(output({{EULER_ENU, 10}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);

    const Bytes valid = measurements({EULER_ENU});
    stream.inject(valid);
    mti.poll();
    Mti_Serial::Packet previous;
    assert(mti.pop_packet(previous) && previous.euler.valid);
    mti.clear_new_euler_flag();
    const auto stats = mti.get_stats();

    delay(100);
    stream.inject(invalid);
    mti.poll();
    assert(!mti.has_decoded_packet());
    assert(!mti.has_new_euler() && !mti.has_new_acc() && !mti.has_new_gyro());
    assert(mti.get_euler().valid && mti.get_euler().roll == previous.euler.roll &&
           mti.get_euler().updated_ms == previous.euler.updated_ms);
    assert(mti.get_stats().frames_bad_checksum == stats.frames_bad_checksum + bad_checksums);
    assert(mti.get_stats().frames_bad_length == stats.frames_bad_length + bad_lengths);

    delay(100);
    stream.inject(valid);
    mti.poll();
    Mti_Serial::Packet recovered;
    assert(mti.pop_packet(recovered) && recovered.euler.valid && mti.has_new_euler());
    assert(recovered.euler.roll == 1.5f && recovered.euler.pitch == -2.f && recovered.euler.yaw == 0.25f);
    assert(recovered.euler.updated_ms > previous.euler.updated_ms);
    assert(!mti.has_decoded_packet());
    stream.verify_complete();
}

void test_reject_bad_checksum()
{
    Bytes invalid = measurements({EULER_ENU});
    invalid.back() ^= 1;
    check_bad_measurement_frame_recovery(invalid, 1, 0);
}

void test_reject_invalid_measurement_length()
{
    Bytes payload;
    append_u16(payload, EULER_ENU);
    payload.push_back(12);
    payload.insert(payload.end(), {0x3F, 0xC0, 0, 0, 0xC0, 0, 0, 0});
    // The Xbus checksum is valid, but the measurement block is incomplete.
    check_bad_measurement_frame_recovery(frame(0x36, payload), 0, 1);
}

void test_skip_non_finite_measurements()
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect_begin(output({{EULER_ENU, 10}, {ACCELERATION, 10}, {RATE_OF_TURN, 10}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);

    stream.inject(measurements({EULER_ENU, ACCELERATION, RATE_OF_TURN}));
    mti.poll();
    Mti_Serial::Packet previous;
    assert(mti.pop_packet(previous));
    assert(previous.euler.valid && previous.acc.valid && previous.gyro.valid);
    mti.clear_new_euler_flag();
    mti.clear_new_acc_flag();
    mti.clear_new_gyro_flag();

    const Bytes nan_first{0x7F, 0xC0, 0, 0, 0xC0, 0, 0, 0, 0x3E, 0x80, 0, 0};
    const Bytes pos_inf_second{0x3F, 0xC0, 0, 0, 0x7F, 0x80, 0, 0, 0x3E, 0x80, 0, 0};
    const Bytes neg_inf_third{0x3F, 0xC0, 0, 0, 0xC0, 0, 0, 0, 0xFF, 0x80, 0, 0};
    const Bytes finite{0x7F, 0x7F, 0xFF, 0xFF, 0xC0, 0x40, 0, 0, 0x3E, 0, 0, 0};

    Bytes payload;
    append_measurement(payload, EULER_ENU, nan_first);
    append_measurement(payload, ACCELERATION, pos_inf_second);
    append_measurement(payload, RATE_OF_TURN, neg_inf_third);
    delay(100);
    stream.inject(frame(0x36, payload));
    mti.poll();
    assert(!mti.has_decoded_packet());
    assert(!mti.has_new_euler() && !mti.has_new_acc() && !mti.has_new_gyro());
    assert(mti.get_euler().roll == previous.euler.roll &&
           mti.get_euler().updated_ms == previous.euler.updated_ms);
    assert(mti.get_raw_acc().y == previous.acc.y &&
           mti.get_raw_acc().updated_ms == previous.acc.updated_ms);
    assert(mti.get_gyro().z == previous.gyro.z &&
           mti.get_gyro().updated_ms == previous.gyro.updated_ms);

    payload.clear();
    append_measurement(payload, ACCELERATION, finite);
    append_measurement(payload, EULER_ENU, nan_first);
    append_measurement(payload, RATE_OF_TURN, finite);
    delay(100);
    stream.inject(frame(0x36, payload));
    mti.poll();
    Mti_Serial::Packet mixed;
    assert(mti.pop_packet(mixed));
    assert(!mixed.euler.valid && mixed.acc.valid && mixed.gyro.valid);
    assert(!mti.has_new_euler() && mti.has_new_acc() && mti.has_new_gyro());
    assert(mti.get_euler().valid && mti.get_euler().roll == previous.euler.roll &&
           mti.get_euler().updated_ms == previous.euler.updated_ms);
    assert(mixed.acc.x == std::numeric_limits<float>::max() && mixed.acc.y == -3.f);
    assert(mixed.gyro.x == std::numeric_limits<float>::max() && mixed.gyro.y == -3.f);

    payload.clear();
    append_measurement(payload, EULER_ENU, finite);
    delay(100);
    stream.inject(frame(0x36, payload));
    mti.poll();
    Mti_Serial::Packet recovered;
    assert(mti.pop_packet(recovered));
    assert(recovered.euler.valid && mti.has_new_euler());
    assert(recovered.euler.roll == std::numeric_limits<float>::max() && recovered.euler.pitch == -3.f);
    assert(recovered.euler.updated_ms > previous.euler.updated_ms);
    stream.verify_complete();
}

void test_unsupported_ambiguous_and_mixed_outputs()
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect_begin(output({{0x2010, 100}})); // Quaternion output is not decoded.
    assert(mti.begin() == Mti_Serial::RESULT_OK);
    assert(mti.has_output_configuration());
    assert(mti.get_coordinate_system() == Mti_Serial::COORD_UNDEFINED);
    assert(mti.get_output_hz() == 0);
    stream.inject(measurements({EULER_ENU, ACCELERATION, RATE_OF_TURN}));
    mti.poll();
    assert(!mti.has_decoded_packet());

    stream.expect_begin(output({{EULER_ENU, 10}, {EULER_NED, 10}, {ACCELERATION, 20}, {RATE_OF_TURN, 50}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);
    assert(mti.has_output_configuration());
    assert(mti.get_coordinate_system() == Mti_Serial::COORD_UNDEFINED);
    assert(mti.get_output_hz() == 0);
    stream.inject(measurements({EULER_ENU, EULER_NED, RATE_OF_TURN}));
    mti.poll();
    Mti_Serial::Packet packet;
    assert(mti.pop_packet(packet));
    assert(!packet.euler.valid && !packet.acc.valid && packet.gyro.valid);
    stream.verify_complete();
}

void test_configure_checks_ack_and_clears_previous_samples()
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect_begin(output({{EULER_NED, 10}, {ACCELERATION, 10}, {RATE_OF_TURN, 10}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);
    stream.inject(measurements({EULER_NED}));
    mti.poll();
    assert(mti.has_decoded_packet() && mti.get_euler().valid);

    assert(mti.configure_output(20, Mti_Serial::COORD_UNDEFINED) == Mti_Serial::RESULT_INVALID_ARG);
    assert(mti.has_output_configuration() && mti.get_coordinate_system() == Mti_Serial::COORD_NED);
    stream.expect_configure(20, EULER_NWU, output({{ACCELERATION, 20}, {RATE_OF_TURN, 20}, {EULER_NWU, 20}}));
    assert(mti.configure_output(20, Mti_Serial::COORD_NWU) == Mti_Serial::RESULT_OK);
    assert(mti.get_coordinate_system() == Mti_Serial::COORD_NWU && mti.get_output_hz() == 20);
    assert(!mti.has_decoded_packet() && !mti.get_euler().valid && !mti.has_new_euler());

    stream.inject(measurements({EULER_NED}));
    mti.poll();
    assert(!mti.has_decoded_packet());
    stream.inject(measurements({EULER_NWU}));
    mti.poll();
    assert(mti.has_decoded_packet() && mti.get_euler().valid);

    stream.expect_configure(20, EULER_ENU, output({{EULER_ENU, 20}, {ACCELERATION, 10}, {RATE_OF_TURN, 20}}));
    assert(mti.configure_output(20, Mti_Serial::COORD_ENU) == Mti_Serial::RESULT_BAD_ACK);
    assert_unknown_output(mti);
    stream.expect_configure(20, EULER_ENU, output({{EULER_NWU, 20}, {ACCELERATION, 20}, {RATE_OF_TURN, 20}}));
    assert(mti.configure_output(20, Mti_Serial::COORD_ENU) == Mti_Serial::RESULT_BAD_ACK);
    assert_unknown_output(mti);
    stream.verify_complete();
}

void test_command_timeout_after_clock_jump()
{
    class Clock_Jump_Stream : public Scripted_Stream
    {
        void flush() override
        {
            // Simulate preemption between the timeout check and the old second clock read.
            clock_reads_before_jump = 2;
            clock_jump_ms = 6;
        }
    } stream;

    Mti_Serial mti(stream);
    stream.expect(0x30, {}, frame(0x31));
    assert(mti.go_to_config(5) == Mti_Serial::RESULT_TIMEOUT);
    stream.verify_complete();
}

void test_unexpected_frame_keeps_original_deadline()
{
    {
        Scripted_Stream stream;
        Mti_Serial mti(stream);
        stream.expect(0x30, {}, {});
        stream.inject_after(3, frame(0x11));
        stream.inject_after(4, frame(0x31));
        assert(mti.go_to_config(5) == Mti_Serial::RESULT_OK);
        stream.verify_complete();
    }

    {
        Scripted_Stream stream;
        Mti_Serial mti(stream);
        stream.expect(0x30, {}, {});
        stream.inject_after(4, frame(0x11));
        stream.inject_after(5, frame(0x31));
        const uint32_t start = millis();
        assert(mti.go_to_config(5) == Mti_Serial::RESULT_TIMEOUT);
        assert(millis() - start == 5);
        stream.verify_complete();
    }
}

void test_command_timeout_during_read()
{
    class Slow_Reply_Stream : public Scripted_Stream
    {
        int read() override
        {
            if (available() == 1)
                delay(5);
            return Scripted_Stream::read();
        }
    } stream;

    Mti_Serial mti(stream);
    stream.expect(0x30, {}, frame(0x31));
    assert(mti.go_to_config(5) == Mti_Serial::RESULT_TIMEOUT);
    stream.verify_complete();
}

void test_command_timeout_across_clock_wrap()
{
    const uint32_t start = std::numeric_limits<uint32_t>::max() - 2;
    now_ms = start;
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect(0x30, {}, {});
    assert(mti.go_to_config(5) == Mti_Serial::RESULT_TIMEOUT);
    assert(millis() - start == 5 && millis() < start);
    stream.verify_complete();
}

void test_read_errors_and_recovery()
{
    Scripted_Stream stream;
    Mti_Serial mti(stream);
    stream.expect_begin({1, 2, 3});
    assert(mti.begin(5) == Mti_Serial::RESULT_BAD_ACK);
    assert_unknown_output(mti);
    stream.expect_begin(Bytes(33 * 4, 0));
    assert(mti.begin(5) == Mti_Serial::RESULT_BAD_ACK);
    assert_unknown_output(mti);

    stream.expect(0x30, {}, frame(0x31));
    stream.expect(0xC0, {}, {});
    stream.expect(0x10, {}, frame(0x11));
    assert(mti.begin(5) == Mti_Serial::RESULT_TIMEOUT);
    assert_unknown_output(mti);

    stream.expect(0x30, {}, frame(0x31));
    stream.expect(0xC0, {}, frame(0xC1, {1, 2, 3}));
    stream.expect(0x10, {}, {});
    assert(mti.begin(5) == Mti_Serial::RESULT_BAD_ACK);
    assert_unknown_output(mti);

    stream.expect(0x30, {}, frame(0x31));
    stream.expect(0xC0, {}, frame(0xC1, output({{EULER_ENU, 10}})));
    stream.expect(0x10, {}, {});
    assert(mti.begin(5) == Mti_Serial::RESULT_TIMEOUT);
    assert_unknown_output(mti);

    stream.expect_configure(10, EULER_ENU, output({{EULER_ENU, 10}, {ACCELERATION, 10}, {RATE_OF_TURN, 10}}), false);
    assert(mti.configure_output(10, Mti_Serial::COORD_ENU, 5) == Mti_Serial::RESULT_TIMEOUT);
    assert_unknown_output(mti);

    stream.expect_begin(output({{EULER_ENU, 10}}));
    assert(mti.begin() == Mti_Serial::RESULT_OK);
    assert(mti.has_output_configuration() && mti.get_coordinate_system() == Mti_Serial::COORD_ENU);
    stream.verify_complete();
}
}

int main()
{
    test_read_and_decode(EULER_ENU, Mti_Serial::COORD_ENU);
    test_read_and_decode(EULER_NED, Mti_Serial::COORD_NED);
    test_read_and_decode(EULER_NWU, Mti_Serial::COORD_NWU);
    test_skip_unexpected_blocks();
    test_reject_bad_checksum();
    test_reject_invalid_measurement_length();
    test_skip_non_finite_measurements();
    test_unsupported_ambiguous_and_mixed_outputs();
    test_configure_checks_ack_and_clears_previous_samples();
    test_read_errors_and_recovery();
    test_command_timeout_after_clock_jump();
    test_unexpected_frame_keeps_original_deadline();
    test_command_timeout_during_read();
    test_command_timeout_across_clock_wrap();
    std::cout << "MTi output configuration, measurements and timeouts: 14 test cases passed\n";
}
