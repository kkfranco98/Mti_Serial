#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

class Stream
{
public:
    virtual ~Stream() = default;
    virtual int available() = 0;
    virtual int read() = 0;
    virtual size_t write(const uint8_t *bytes, size_t size) = 0;
    virtual void flush() = 0;
};

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void yield();
