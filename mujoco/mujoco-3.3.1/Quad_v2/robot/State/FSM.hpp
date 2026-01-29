#pragma once

#include "globals.hpp"
#include "Trajectory.hpp"
#include <memory>

class Trajectory;

class FSM
{
public:
    FSM(std::shared_ptr<Trajectory> T_);
    ~FSM();

    std::array<bool,4> contactschedule();    
    std::array<bool,4> is_contact = {true, true, true, true};

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;    

};

