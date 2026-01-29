// Actuator.cpp
#include "Actuator.hpp"
#include "filter.hpp"
#include <vector>
#include <algorithm>

struct Actuator::Impl {
  filter* F;
  int     numofjoints;
  double  d_cutoff;

  std::vector<double> q, q_old;
  std::vector<double> qd_tustin, qd_tustin_old;
  std::vector<double> qdd_tustin, qdd_tustin_old;

  Impl(int n)
    : F(nullptr),
      numofjoints(n),
      d_cutoff(150.0),
      q(n, 0.0), q_old(n, 0.0),
      qd_tustin(n, 0.0), qd_tustin_old(n, 0.0),
      qdd_tustin(n, 0.0), qdd_tustin_old(n, 0.0)
  {}

  void Receive_data(const mjModel* m, mjData* d) {
    for (int i = 0; i < numofjoints; ++i) {
      q[i] = d->qpos[1+i];
    }
      //* Biarticular
      q[1] = q[0] + q[1];

    for (int i = 0; i < numofjoints; ++i) {

      
      double vel   = F->tustin_derivative(q[i],      q_old[i],      qd_tustin_old[i], d_cutoff);
      double accel = F->tustin_derivative(vel,       qd_tustin_old[i], qdd_tustin_old[i], d_cutoff);

      q_old[i]          = q[i];
      qd_tustin_old[i]  = vel;
      qdd_tustin_old[i] = accel;

      qd_tustin[i]  = vel;
      qdd_tustin[i] = accel;

      // std::clamp(qd_tustin[i], -20.0, 20.0);
      // 1) qvel[1] saturation
      if (qd_tustin[0] > 20)  qd_tustin[0] = 20;
      if (qd_tustin[0] < -20) qd_tustin[0] = -20;

      // 2) sum saturation
      if (qd_tustin[1] > 20) {
          std::cout << "qb Limit" << std::endl;
          qd_tustin[1] = 20;
      }
      if (qd_tustin[1] < -20) {
          qd_tustin[1] = -20;
      }


    }

  }
  
};

Actuator::Actuator(int n)
  : pimpl_(std::make_unique<Impl>(n))
{}

Actuator::~Actuator() = default;

void Actuator::Receive_data(const mjModel* m, mjData* d) {
  pimpl_->Receive_data(m, d);
}

double Actuator::get_joint_angle(int num) {
  return pimpl_->q[num];
}

double Actuator::get_joint_vel(int num){
  return pimpl_->qd_tustin[num];
}

double Actuator::get_numofjoints(){
  return pimpl_->numofjoints;
}