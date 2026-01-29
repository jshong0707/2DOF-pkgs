// Trajectory.hpp
#pragma once

#include <memory>
#include <vector>
#include "globals.hpp"

class Body;
class robot_parameter;

class Trajectory {
public:

    Trajectory(std::shared_ptr<robot_parameter> pino_,
               std::shared_ptr<Body> Body_);
    ~Trajectory();

    VectorXd custom_leg_traj(double t);
    VectorXd Hold();
    VectorXd swing_traj(double t);
    VectorXd Traj(double t);
    Vector3d get_foot_pos(int Leg_num);
    std::array<bool,4> FSM();
    std::vector<std::array<bool,4>> contact_schedule(double t, int horizon, double dt);

private:

    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};
