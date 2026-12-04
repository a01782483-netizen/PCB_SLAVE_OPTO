#pragma once

#include <cstdint>
#include "SimpleI2C.h"

class rgb_sensor
{
public:
    enum Color { UNKNOWN, RED, GREEN };

    struct Reading {
        uint16_t red = 0;
        uint16_t green = 0;
        uint16_t blue = 0;
        uint16_t clear = 0;

        float red_percent = 0;
        float green_percent = 0;
        float blue_percent = 0;

        bool saturated = false;
        bool valid = false;
    };

    struct Range {
        float red_min, red_max;
        float green_min, green_max;
        float blue_min, blue_max;
    };

    rgb_sensor(SimpleI2C &bus);

    bool begin();
    bool read(Reading &output);

    bool setRanges(Range &red,
                   Range &green,
                   uint16_t min_clear);

    Color getColor(Reading &reading);

private:
    SimpleI2C &bus_;

    bool started_ = false;
    bool measuring_ = false;
    bool ranges_set_ = false;

    int64_t last_time_ = 0;

    Range red_range_ = {};
    Range green_range_ = {};

    uint16_t min_clear_ = 0;

    bool writeRegister(uint8_t reg, uint8_t value);
};