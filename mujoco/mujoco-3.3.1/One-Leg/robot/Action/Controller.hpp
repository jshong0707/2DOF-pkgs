#pragma once

#include <memory>
#include <Eigen/Core>


using namespace Eigen;

class Controller
{
public:
    Controller();
    ~Controller();              

    Vector2d j_PID(const Vector2d& error, const Vector2d& error_old);
    Vector2d PID(const Vector2d& error, const Vector2d& error_old);
    double Admittance(double omega_n, double zeta, double k, double Fz);
    double Virtual_Admittance(double omega_n, double zeta, double k, double v_Fz);
    double Virtual_Force(double pc, double dpc);
private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};
