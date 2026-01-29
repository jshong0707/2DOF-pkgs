#pragma once

#include <memory>
#include <vector>
#include <mujoco/mjmodel.h>
#include <mujoco/mjdata.h>
#include "globals.hpp"

class robot_parameter;
class Trajectory;
class Body;
class MPC;
class Controller;
class FSM;

class Integrate
{
public:
  Integrate(std::shared_ptr<robot_parameter> P_,
            std::shared_ptr<Trajectory>      T_,
            std::shared_ptr<Body>            B_, 
            std::shared_ptr<Controller>      C_,
            std::shared_ptr<FSM>             F_);
  ~Integrate();

  void sensor_measure(const mjModel* m, mjData* d);
  void get_error(double t);
  void Leg_controller();
  void Data_log();

  Eigen::Vector3d get_FL_J_input();
  Eigen::Vector3d get_FR_J_input();
  Eigen::Vector3d get_RL_J_input();
  Eigen::Vector3d get_RR_J_input();

  Eigen::VectorXd get_leg_pos_ref();
  Eigen::VectorXd get_leg_pos();
  Eigen::VectorXd get_x0();
  Eigen::VectorXd get_x_ref();
  Eigen::VectorXd get_opt_GRF(int leg);

  struct Logging_data
  {
      double t = 0;
      //* LEG STATE
        Vector3d leg_pos[4] = {}; 
        Vector3d leg_pos_ref[4] = {};
        Vector3d leg_vel[4] = {};
        Vector3d leg_vel_ref[4] = {};
        Vector3d GRF[4] = {};

      //* BODY STATE
        Vector3d body_pos = {};
        Vector3d body_vel = {};
        Vector3d body_ang = {};
        Vector3d body_angvel = {};

      double z_vel = 0;
      double Fz = 0;
  };

  Logging_data get_logging_data();

private:
  struct Impl;
  std::unique_ptr<Impl> pimpl_;
};
