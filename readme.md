# Mti_Serial

Minimal Arduino library for Mti

Lightweight, non-blocking parser based on `Stream`, designed for embedded systems.

---

## Quick Example

```cpp
#include <Arduino.h>
#include "Mti_Serial.h"

HardwareSerial SerialMti(2);
Mti_Serial mti(SerialMti);
bool mti_ready = false;

void setup()
{
    Serial.begin(115200);
    SerialMti.begin(115200, SERIAL_8N1, 33, 32);

    mti_ready = mti.begin() == Mti_Serial::RESULT_OK;
    // To replace the existing output with Euler, acceleration and gyro at
    // 10 Hz, explicitly call mti.configure_output(10, Mti_Serial::COORD_ENU).
}

void loop()
{
    if (!mti_ready)
        return;

    mti.poll();

    if (mti.has_new_euler())
    {
        auto &e = mti.get_euler();

        Serial.print(e.roll);
        Serial.print(", ");
        Serial.print(e.pitch);
        Serial.print(", ");
        Serial.println(e.yaw);

        mti.clear_new_euler_flag();
    }
}
```

---

## Output Configuration

`begin()` requires an initialized transport. It reads the sensor's active
output configuration in Config mode and returns to Measurement mode without
writing settings. Check the returned `Result` before using samples.

`configure_output(hz, coord)` explicitly requests Euler angles, acceleration
and angular velocity as Float32. It verifies the returned DataIDs and
frequencies before accepting the new output. Euler angles support ENU, NED
and NWU; acceleration and angular velocity use sensor-fixed outputs.

`has_output_configuration()` confirms the configuration exchange, not the
availability of supported samples. For example, a sensor streaming only
quaternions can initialize successfully, but the library does not publish
quaternion measurements. `get_coordinate_system()` returns `COORD_UNDEFINED`
without unambiguous supported Euler angles, and `get_output_hz()` returns zero
when the supported outputs have no common known rate.

## Host Tests

These tests exercise the real parser and configuration exchange over a
scripted Arduino `Stream`, without a sensor or bridge:

```sh
c++ -std=c++11 -I tests/host -I src src/Mti_Serial.cpp tests/host/output_configuration.cpp -o /tmp/mti_output_test
/tmp/mti_output_test
```

## Notes

* Unofficial library
* Designed for simplicity and easy extension

