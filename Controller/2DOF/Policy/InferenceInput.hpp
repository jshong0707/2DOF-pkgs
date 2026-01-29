#pragma once

#include <array>
#include <cstdint>       // uint16_t, int8_t
#include <atomic>

#define DOF 2


struct DeLaN_Input {

    std::array<double,   DOF> q{};
    std::array<double,   DOF> dq{};
    std::array<double,   DOF> ddq{};
    
};

struct DeLaN_Output {
    
    std::array<double,   DOF> tau{};    
};