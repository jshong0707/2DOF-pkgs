#pragma once

#include <iostream>
#include <memory>
#include <vector>
#include <cmath>
#include <Eigen/Core>

using namespace Eigen;
using namespace std;

class Trajectory
{
public:
    Trajectory(/* args */);
    ~Trajectory();
    void set_holding_traj(Vector2d target_Taskpos);
    void set_homing_traj(double current_t, Vector2d current_Jointpos);
    Vector2d get_homing_traj(double t, double L);
    Vector2d update_traj(int mode, double t, double L);
    

private:    
    struct Impl;
    std::unique_ptr<Impl> pimpl_;

};

