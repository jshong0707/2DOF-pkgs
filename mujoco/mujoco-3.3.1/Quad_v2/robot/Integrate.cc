#include "Integrate.hpp"
#include "robot_parameter.hpp"
#include "Trajectory.hpp"
#include "Body.hpp"
#include "DDPSolver.hpp"
#include "Controller.hpp"
#include "FSM.hpp"
#include <array>

struct Integrate::Impl {
  std::shared_ptr<robot_parameter> pino_;
  std::shared_ptr<Trajectory> Traj_;
  std::shared_ptr<Body> Body_; 
  std::shared_ptr<Controller> Ctrl_;
  std::shared_ptr<FSM> FSM_;

  double t = 0;
  // double optimization_t = 0;
  // double mpc_dt = 0;

  Eigen::VectorXd q = VectorXd::Zero(19);
  Eigen::VectorXd qd = VectorXd::Zero(18);
  Eigen::VectorXd qdd = VectorXd::Zero(18);
  Eigen::Vector3d FB_input[4] {};
  Eigen::Vector3d Joint_input[4] {};
  Eigen::VectorXd opt_u = Eigen::VectorXd::Zero(12);
  Eigen::Vector3d opt_GRF[4] {};
  bool Contact[4] = {false, false, false, false};
  bool Contact_traj[4];

  Eigen::VectorXd leg_pos;
  Eigen::VectorXd leg_pos_ref;
  Eigen::Vector3d pos_err[4], pos_err_old[4];
  std::array<bool,4> is_contact;

  Impl(std::shared_ptr<robot_parameter> P_,
       std::shared_ptr<Trajectory>      T_,
       std::shared_ptr<Body>            B_,
       std::shared_ptr<Controller>      C_,
       std::shared_ptr<FSM>             F_)
    : pino_(std::move(P_)),
      Traj_(std::move(T_)),
      Body_(std::move(B_)),
      Ctrl_(std::move(C_)),
      FSM_(std::move(F_))
  {
    // Initialize
    // mpc_dt = M.get_dt();

    for(int i=0;i<4;i++){
      FB_input[i].setZero();
      opt_GRF[i].setZero();
      pos_err[i].setZero();
      pos_err_old[i].setZero();
      Contact[i] = Contact_traj[i] = true;
    }
      leg_pos_ref.setZero(12);
  }

      Logging_data make_logging_data()
    {
        Integrate::Logging_data data;

        data.t = t;
        for(int i = 0; i < 4; i++)
        {
          data.leg_pos[i]     = pino_->get_leg_pos(i);
          data.leg_pos_ref[i] = Traj_->Traj(t).segment<3>(3*i);
        }

        data.body_ang = pino_->get_x0().segment<3>(0);
        data.body_pos = pino_->get_x0().segment<3>(3);
        data.body_angvel = pino_->get_x0().segment<3>(6);
        data.body_vel = pino_->get_x0().segment<3>(9);

        return data;
    }
};

Integrate::Integrate(std::shared_ptr<robot_parameter> P_,
                     std::shared_ptr<Trajectory>      T_,
                     std::shared_ptr<Body>            B_,
                     std::shared_ptr<Controller>      C_,
                     std::shared_ptr<FSM>             F_)
  : pimpl_(std::make_unique<Impl>(std::move(P_),
                                  std::move(T_),
                                  std::move(B_),
                                  std::move(C_),
                                  std::move(F_)))
{}

Integrate::~Integrate() = default;

void Integrate::sensor_measure(const mjModel* m, mjData* d) {
    
  auto &p = *pimpl_;
  p.t = d->time;
  for(int k=0;k<19;k++) p.q[k] = d->qpos[k];

  Eigen::Quaterniond qm(d->qpos[3], d->qpos[4], d->qpos[5], d->qpos[6]); // (w,x,y,z)
  qm.normalize();
  // Match between urdf and mjcf
    p.q[3] = qm.x(); // qx  
    p.q[4] = qm.y(); // qy
    p.q[5] = qm.z(); // qz
    p.q[6] = qm.w(); // w


  Vector3d vB, wB;
    vB << d->sensordata[0], d->sensordata[1], d->sensordata[2]; // 앞 3개 선속
    wB << d->sensordata[3], d->sensordata[4], d->sensordata[5]; // 뒤 3개 각속  

    // (5) Pinocchio 일반화속도 v의 순서 = [linear; angular]

  p.qd.setZero(18);
  p.qd.head<3>()     = vB; // 앞 3개 선속
  p.qd.segment<3>(3) = wB; // 뒤 3개 각속
  for (int k = 6; k < 18; ++k) p.qd[k] = d->qvel[k]; // 나머지 조인트

  
  for(int k=0;k<18;k++) p.qdd[k] = d->qacc[k];

  p.pino_->robot_param(p.q, p.qd, p.qdd);
  // p.B.sensor_measure(m, d);

//   p.M.foot_vector(m, d);
}

void Integrate::get_error(double /*unused*/) {
  auto &i = *pimpl_;
  i.leg_pos_ref = i.Traj_->Traj(i.t);
  for(int k=0;k<4;k++) i.pos_err_old[k] = i.pos_err[k];
  for(int k=0;k<4;k++){
    i.pos_err[k] = i.leg_pos_ref.segment<3>(3*k)
                 - i.pino_->get_leg_pos(k);
    
  }
}

void Integrate::Leg_controller() {

  pimpl_->is_contact = pimpl_->FSM_->contactschedule();
  
  for(int k=0;k<4;k++){
    if(!pimpl_->is_contact[k])
      pimpl_->FB_input[k] = pimpl_->Ctrl_->FB_controller(pimpl_->pos_err[k], pimpl_->pos_err_old[k], k);
    else
      pimpl_->FB_input[k] = Eigen::Vector3d::Zero();
  }


  // i.F_Joint_input[0] = i.pino_->get_Jacb(0).transpose() * (i.opt_GRF[0] + i.FB_input[0]);
  // i.F_Joint_input[1] = i.pino_->get_Jacb(1).transpose() * (i.opt_GRF[1] + i.FB_input[1]);
  // i.B_Joint_input[0] = i.pino_->get_Jacb(2).transpose() * (i.opt_GRF[2] + i.FB_input[2]);
  // i.B_Joint_input[1] = i.pino_->get_Jacb(3).transpose() * (i.opt_GRF[3] + i.FB_input[3]);
  pimpl_->Joint_input[0] = pimpl_->pino_->get_Jacb(0).transpose() * (pimpl_->FB_input[0]);
  pimpl_->Joint_input[1] = pimpl_->pino_->get_Jacb(1).transpose() * (pimpl_->FB_input[1]);
  pimpl_->Joint_input[2] = pimpl_->pino_->get_Jacb(2).transpose() * (pimpl_->FB_input[2]);
  pimpl_->Joint_input[3] = pimpl_->pino_->get_Jacb(3).transpose() * (pimpl_->FB_input[3]);


}

void Integrate::Data_log() {

  for(int k=0;k<4;k++){
    pimpl_->leg_pos.segment<3>(3*k)
      = pimpl_->pino_->get_leg_pos(k);
  }
}

Eigen::Vector3d Integrate::get_FL_J_input() { return pimpl_->Joint_input[0]; }
Eigen::Vector3d Integrate::get_FR_J_input() { return pimpl_->Joint_input[1]; }
Eigen::Vector3d Integrate::get_RL_J_input() { return pimpl_->Joint_input[2]; }
Eigen::Vector3d Integrate::get_RR_J_input() { return pimpl_->Joint_input[3]; }

Eigen::VectorXd Integrate::get_leg_pos_ref() { return pimpl_->leg_pos_ref; }
Eigen::VectorXd Integrate::get_leg_pos()     { return pimpl_->leg_pos; }
// Eigen::VectorXd Integrate::get_x0()          { return pimpl_->Body_->get_x0(); }
// Eigen::VectorXd Integrate::get_x_ref()       { return pimpl_->Body_->get_x_ref(pimpl_->t); }
Eigen::VectorXd Integrate::get_opt_GRF(int leg) { return pimpl_->opt_GRF[leg]; }

Integrate::Logging_data Integrate::get_logging_data() {return pimpl_->make_logging_data();}