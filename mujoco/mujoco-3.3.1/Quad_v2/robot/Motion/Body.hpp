// Body.hpp
#pragma once

#include <memory>
#include <mujoco/mjmodel.h>
#include <mujoco/mjdata.h>
#include "globals.hpp"
#include "robot_parameter.hpp"

class filter;

class Body {
public:
  Body(std::shared_ptr<robot_parameter> pino);
  ~Body();

  Eigen::VectorXd get_x_ref(double t);
  Eigen::VectorXd get_z_ref(double t);

  void init_x_ref_mpc(int horizon, double sampling_time);

  Eigen::Matrix3d  get_R()        const;
  int              get_Task()     const;


private:
  struct Impl;
  std::unique_ptr<Impl> pimpl_;
};
