#include "Mti_Serial.h"

#include <cassert>
#include <deque>
#include <initializer_list>
#include <iostream>
#include <utility>
#include <vector>

static uint32_t now_ms = 1;
uint32_t millis() { return now_ms; }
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

Bytes measurements(std::initializer_list<uint16_t> ids)
{
    const Bytes floats{0x3F, 0xC0, 0, 0, 0xC0, 0, 0, 0, 0x3E, 0x80, 0, 0};
    const Bytes fixed{0, 0x18, 0, 0, 0, 0x08, 0, 0, 0, 0x04, 0, 0};
    Bytes bytes;
    for (const uint16_t id : ids)
    {
        append_u16(bytes, id);
        bytes.push_back(12);
        const auto &data = (id & 0x3) == 1 ? fixed : floats;
        bytes.insert(bytes.end(), data.begin(), data.end());
    }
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

    void verify_complete() const { assert(_commands.empty()); }
    int available() override { return static_cast<int>(_reads.size()); }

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
    std::deque<std::pair<Bytes, Bytes>> _commands;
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
    test_unsupported_ambiguous_and_mixed_outputs();
    test_configure_checks_ack_and_clears_previous_samples();
    test_read_errors_and_recovery();
    std::cout << "MTi output configuration: 7 test cases passed\n";
}
