#pragma once

#include <cstdint>

struct SamplePacket{
    uint32_t sequence = 0;

    int light_level = 0;
};