// Body.cpp
#include "Body.hpp"
#include "filter.hpp"
#include <cmath>

struct Body::Impl {
  std::shared_ptr<robot_parameter> pino;
  int             N_Task;
  filter*         F;

  Eigen::VectorXd x0;

  Eigen::VectorXd x_ref;
  Eigen::VectorXd z_ref;

  Eigen::Matrix3d exp_omega_dt;
  int   horizon;
  int   nx;
  double MPC_dt;
  double dt;

  Impl(std::shared_ptr<robot_parameter> p)
    : pino(std::move(p)),
      N_Task(0),
      F(nullptr),

      horizon(0),
      nx(12),
      MPC_dt(0.0),
      dt(0.001)
  {
    x0    = Eigen::VectorXd::Zero(12);
    x_ref = Eigen::VectorXd::Zero(12);
    z_ref = Eigen::VectorXd::Zero(12*2*horizon);

  }



  Eigen::VectorXd get_x_ref(double t) {
    // 기본 trot reference
    x_ref << 0,        // roll
             0,        // pitch
             0.0*t,    // yaw
             0.0*t,       // x
             0,        // y
             0.3536,   // z
             0,        // roll dot
             0,        // pitch dot
             0.0,      // yaw dot
             0.0,       // x dot
             0,        // y dot
             0;        // z dot

    return x_ref;
  }

  void init_x_ref_mpc(int h, double sampling_time) {
    horizon = h;
    MPC_dt   = sampling_time;
    z_ref.resize(nx * 2 * horizon);
    z_ref.setZero();
  }

  Eigen::VectorXd get_z_ref(double t) {
    // mpc horizon reference
    for(int k=0; k<horizon; ++k) {
      z_ref.segment(k*nx*2, nx) = get_x_ref(t + k*MPC_dt);
    }
    return z_ref;
  }


};

// Body public API 위임
Body::Body(std::shared_ptr<robot_parameter> pino)
  : pimpl_(std::make_unique<Impl>(std::move(pino))) {}

Body::~Body() = default;



Eigen::VectorXd Body::get_x_ref(double t) {
  return pimpl_->get_x_ref(t);
}

Eigen::VectorXd Body::get_z_ref(double t) {
  return pimpl_->get_z_ref(t);
}



int Body::get_Task() const {
  return pimpl_->N_Task;
}
