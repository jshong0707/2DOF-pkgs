#include "robot_parameter.hpp"

// Pinocchio 헤더는 CPP 파일에서만 포함
#include <pinocchio/fwd.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/math/rpy.hpp>

#include <iostream>

struct robot_parameter::Impl
{
    shared_ptr<pinocchio::Model> model_;
    shared_ptr<pinocchio::Data>  data_;

    const string imu_frame = "imu_link";

    const std::array<std::array<string,4>,4> legs = {{
      { "FLHAA_point", "FLHIP",  "FLKNEE",  "FL_foot" },
      { "FRHAA_point", "FRHIP",  "FRKNEE",  "FR_foot" },
      { "RLHAA_point", "RLHIP",  "RLKNEE",  "RL_foot" },
      { "RRHAA_point", "RRHIP",  "RRKNEE",  "RR_foot" }
    }};

    const vector<string> foot_frames = 
    {legs[0][3], legs[1][3], legs[2][3], legs[3][3]};

    std::array<Vector3d,4> leg_pos;    // HAA→foot 위치
    std::array<Vector3d,4> leg_pos_W;    // HAA→foot 위치
    std::array<Matrix3d,4> J_B;        // Body 프레임 자코비안
    std::array<Vector3d,4> foot_vector;
    Matrix3d              R_BW;       // Body→World 회전
    Vector3d              rpy;        // yaw‑pitch‑roll
    Quaterniond quat;
    VectorXd q;
    VectorXd qd;
    VectorXd x0 = VectorXd::Zero(12); // Body State
    
    

    Impl()
    {
      constexpr char URDF[] = "../urdf/Yalla.urdf";
      
      model_ = std::make_shared<pinocchio::Model>();
      pinocchio::urdf::buildModel(URDF, *model_);

      data_ = std::make_shared<pinocchio::Data>(*model_);

      std::cout << "Pinocchio model loaded successfully!\n"
                << ", nq = "    << model_->nq    << "\n";

    }

    
  void robot_param(const Eigen::VectorXd &pos,
                   const Eigen::VectorXd &vel,
                   const Eigen::VectorXd &acc)
  {
    using namespace pinocchio;

    q = pos;
    qd = vel;
    
    pinocchio::normalize(*model_, q);
    forwardKinematics(*model_, *data_, q, qd);
    computeJointJacobians(*model_, *data_, q);
    updateFramePlacements(*model_, *data_);

    const auto &oMf_imu = data_->oMf[model_->getFrameId(imu_frame)];
    R_BW = oMf_imu.rotation();
    
    //* Jacobian Calculations
      for(int i = 0; i < 4; ++i)
      {
        // HAA→foot 변환
        const auto &oMf_HAA  = data_->oMf[ model_->getFrameId(legs[i][0]) ];
        const auto &oMf_foot = data_->oMf[ model_->getFrameId(legs[i][3]) ];
        auto T_HAA2foot = oMf_HAA.inverse() * oMf_foot;
        auto T_imu2foot = oMf_imu.inverse() * oMf_foot;

        leg_pos[i] = T_HAA2foot.translation();
        leg_pos_W[i] = data_->oMf[ model_->getFrameId(legs[i][3]) ].translation();
        foot_vector[i] = T_imu2foot.translation();

        // cout <<  "============================== Position ===============================" << endl;
        // cout << leg_pos[0][0] << "  " << leg_pos[0][1] << "  " << leg_pos[0][2] << endl;
        // cout << leg_pos[1][0] << "  " << leg_pos[1][1] << "  " << leg_pos[1][2] << endl;
        // cout << leg_pos[2][0] << "  " << leg_pos[2][1] << "  " << leg_pos[2][2] << endl;
        // cout << leg_pos[3][0] << "  " << leg_pos[3][1] << "  " << leg_pos[3][2] << endl;

        // cout << i << ": " << oMf_HAA.translation()[0] << "    "   << oMf_HAA.translation()[1] << "    " << oMf_HAA.translation()[2] << endl;
        // cout << i << ": " << oMf_foot.translation()[0] << "    " << oMf_foot.translation()[1] << "    " << oMf_foot.translation()[2] << endl;
        
      //* World‑aligned Jacobian → Body frame
        Eigen::MatrixXd J6(6, model_->nv);
        getFrameJacobian(
          *model_, *data_,
          model_->getFrameId(legs[i][3]),
          LOCAL_WORLD_ALIGNED,
          J6
        );

      //* Jacobian for each leg at Body Frame
        J_B[i] = R_BW.transpose()
              * J6.block(0, 6 + 3*i, 3, 3);
      }
      
        rpy = rpy::matrixToRpy(R_BW);
      
      x0 << rpy[0], rpy[1], rpy[2],
            q[0], q[1], q[2],
            qd[3], qd[4], qd[5],
            qd[0], qd[1], qd[2];

      
  }

  

  Eigen::Vector3d get_leg_pos(int i) const { return leg_pos[i]; }
  Eigen::Vector3d get_leg_pos_W(int i) const { return leg_pos_W[i]; }
  Eigen::Matrix3d get_Jacb   (int i) const { return J_B[i];   }
  Eigen::Vector3d get_rpy    ()    const { return rpy;      }
  Eigen::Matrix3d get_R      ()    const { return R_BW;     }
  std::vector<std::string> get_foot_frame () const {return foot_frames;}

};


robot_parameter::robot_parameter()
 : pimpl_(std::make_unique<Impl>()) 
{}

robot_parameter::~robot_parameter() = default;


void robot_parameter::robot_param(const Eigen::VectorXd &pos,
                                 const Eigen::VectorXd &vel,
                                 const Eigen::VectorXd &acc)
{
  pimpl_->robot_param(pos, vel, acc);
}

Eigen::Vector3d robot_parameter::get_leg_pos(int i) const {return pimpl_->get_leg_pos(i);}
Eigen::Vector3d robot_parameter::get_leg_pos_W(int i) const {return pimpl_->get_leg_pos_W(i);}
Eigen::Matrix3d robot_parameter::get_Jacb(int i) const {return pimpl_->get_Jacb(i);}
Eigen::Vector3d robot_parameter::get_rpy() const {return pimpl_->get_rpy();}
Eigen::Matrix3d robot_parameter::get_R() const {return pimpl_->get_R();}
std::vector<std::string> robot_parameter::get_foot_frame() const {return pimpl_->get_foot_frame();}
std::shared_ptr<pinocchio::Model> robot_parameter::getModel() const {return pimpl_->model_; }
std::shared_ptr<pinocchio::Data> robot_parameter::getData() const {return pimpl_->data_; }
VectorXd robot_parameter::get_q() const {return pimpl_->q; }
VectorXd robot_parameter::get_qd() const {return pimpl_->qd;}
VectorXd robot_parameter::get_x0() const {return pimpl_->x0;}
  