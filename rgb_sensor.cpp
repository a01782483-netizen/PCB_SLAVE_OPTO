#include "rgb_sensor.h"
#include "esp_timer.h"

rgb_sensor::rgb_sensor(SimpleI2C &bus) : bus_(bus)
{
}

bool rgb_sensor::writeRegister(uint8_t reg, uint8_t value)
{
    uint8_t message[2] = {
        uint8_t(0x80 | reg),
        value
    };

    bus_.write(0x29, message, 2);

    // Read back to confirm the setting.
    uint8_t received = 0;

    if (bus_.readRegister(
            0x29, 0x80 | reg, &received, 1) != 1) {
        return false;
    }

    return received == value;
}

bool rgb_sensor::begin()
{
    started_ = false;
    measuring_ = false;

    uint8_t id = 0;

    if (bus_.readRegister(0x29, 0x92, &id, 1) != 1) {
        return false;
    }

    if (id != 0x44 && id != 0x4D) {
        return false;
    }

    if (!writeRegister(0x00, 0x00)) return false;
    if (!writeRegister(0x01, 0xD6)) return false; // 100.8 ms
    if (!writeRegister(0x0F, 0x01)) return false; // Gain 4x
    if (!writeRegister(0x00, 0x01)) return false; // Power on

    last_time_ = esp_timer_get_time();
    started_ = true;

    return true;
}

bool rgb_sensor::read(Reading &output)
{
    output = Reading{};

    if (!started_) {
        return false;
    }

    int64_t now = esp_timer_get_time();

    // Allow the oscillator to start before enabling measurements.
    if (!measuring_) {
        if (now - last_time_ < 10000) {
            return false;
        }

        if (!writeRegister(0x00, 0x03)) {
            return false;
        }

        measuring_ = true;
        last_time_ = esp_timer_get_time();

        return false;
    }

    // Allow enough time for another measurement.
    if (now - last_time_ < 110000) {
        return false;
    }

    last_time_ = now;

    uint8_t status = 0;

    if (bus_.readRegister(0x29, 0x93, &status, 1) != 1) {
        return false;
    }

    if ((status & 0x01) == 0) {
        return false;
    }

    uint8_t data[8] = {};

    if (bus_.readRegister(0x29, 0xB4, data, 8) != 8) {
        return false;
    }

    // Combine the two bytes of each channel.
    output.clear = data[0] | (data[1] << 8);
    output.red   = data[2] | (data[3] << 8);
    output.green = data[4] | (data[5] << 8);
    output.blue  = data[6] | (data[7] << 8);

    output.saturated =
        output.clear >= 43008 ||
        output.red >= 43008 ||
        output.green >= 43008 ||
        output.blue >= 43008;

    float total = float(output.red) + output.green + output.blue;

    output.valid = total > 0 && !output.saturated;

    if (output.valid) {
        output.red_percent   = output.red / total * 100;
        output.green_percent = output.green / total * 100;
        output.blue_percent  = output.blue / total * 100;
    }

    return true;
}

bool rgb_sensor::setRanges(Range &red,
                           Range &green,
                           uint16_t min_clear)
{
    // Verify that every percentage range is between 0 and 100.
    Range ranges[2] = {red, green};

    ranges_set_ = false;

    for (int i = 0; i < 2; i++) {
        if (!(ranges[i].red_min >= 0 &&
              ranges[i].red_max <= 100 &&
              ranges[i].red_min <= ranges[i].red_max &&
              ranges[i].green_min >= 0 &&
              ranges[i].green_max <= 100 &&
              ranges[i].green_min <= ranges[i].green_max &&
              ranges[i].blue_min >= 0 &&
              ranges[i].blue_max <= 100 &&
              ranges[i].blue_min <= ranges[i].blue_max)) {
            return false;
        }
    }

    if (min_clear >= 43008) {
        return false;
    }

    red_range_ = red;
    green_range_ = green;
    min_clear_ = min_clear;
    ranges_set_ = true;

    return true;
}

rgb_sensor::Color rgb_sensor::getColor(Reading &reading)
{
    if (!ranges_set_ || !reading.valid ||
        reading.saturated || reading.clear < min_clear_) {
        return UNKNOWN;
    }

    bool is_red =
        reading.red_percent >= red_range_.red_min &&
        reading.red_percent <= red_range_.red_max &&
        reading.green_percent >= red_range_.green_min &&
        reading.green_percent <= red_range_.green_max &&
        reading.blue_percent >= red_range_.blue_min &&
        reading.blue_percent <= red_range_.blue_max;

    bool is_green =
        reading.red_percent >= green_range_.red_min &&
        reading.red_percent <= green_range_.red_max &&
        reading.green_percent >= green_range_.green_min &&
        reading.green_percent <= green_range_.green_max &&
        reading.blue_percent >= green_range_.blue_min &&
        reading.blue_percent <= green_range_.blue_max;

    if (is_red && !is_green) {
        return RED;
    }

    if (is_green && !is_red) {
        return GREEN;
    }

    return UNKNOWN;
}