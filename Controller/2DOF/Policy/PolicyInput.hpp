#pragma once

#define DOF 2

struct Policy_Input
{
    // joint
    double q[DOF]  = {0.0, 0.0};   // 2
    double dq[DOF] = {0.0, 0.0};   // 2

    // base vertical dynamics in world frame
    double base_dz_w  = 0.0;       // 1
    double base_ddz_w = 0.0;       // 1

    // contact
    bool contact_flag = false;     // 1 (will be encoded as 0.0/1.0 in obs)

    // last action
    double last_action[DOF] = {0.0, 0.0};  // 2
};

struct Policy_Output
{
    double action[DOF] = {0.0, 0.0};
};
