#pragma once

#include <iostream>
#include <cmath>
#include <memory>
#include <iostream>
#include <vector>
#include <Eigen/Core>

#define DOF 2

using namespace Eigen;

class NetworkController
{
public:
    NetworkController();
    ~NetworkController();

    void get_tau_delan(const std::array<double, DOF>& tau);
    Vector2d DeLaN_DOB(Vector2d& ctrl_input);
    Vector2d get_dhat();
    
private:

    struct Impl;
    std::unique_ptr<Impl> pimpl_;    
};