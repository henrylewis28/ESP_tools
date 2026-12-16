#pragma once

#include <cstdint>

struct SamplePacket{
    uint32_t sequence = 0;

    int light_level = 0;
};

struct ControllerCommand{
    uint32_t sequence = 0;
    uint64_t timestamp_us;

    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw_rate = 0.0f;
    float height_rate = 0.0f;
};