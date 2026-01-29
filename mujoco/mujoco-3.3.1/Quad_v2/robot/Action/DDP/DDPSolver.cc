#include <DDPSolver.hpp>

#include <algorithm>

#include "ModelBuilder.hpp"
#include "CostBuilder.hpp"

#include <crocoddyl/core/solvers/ddp.hpp>
#include <crocoddyl/core/solvers/fddp.hpp>
#include <crocoddyl/core/solvers/box-fddp.hpp>


#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/contact-fwddyn.hpp>
#include <crocoddyl/multibody/actuations/floating-base.hpp>
#include <crocoddyl/core/utils/callbacks.hpp>
#include <crocoddyl/multibody/data/contacts.hpp>


struct DDPSolver::Impl {

  // === members ===
  std::shared_ptr<ModelBuilder> modelbuilder_;
  std::shared_ptr<CostBuilder>  costbuilder_;

  //TODO:: Horzion에 따라 input이 0이기도하고 매우 크기도 하다.
  double dt      = 0.01;
  int    Horizon = 20;

  std::vector<std::shared_ptr<crocoddyl::ActionModelAbstract>> models;
  std::shared_ptr<crocoddyl::ShootingProblem>                  problem;
  std::shared_ptr<crocoddyl::StateMultibody> state_; 
  // std::unique_ptr<crocoddyl::SolverDDP>                        solver;
  // std::unique_ptr<crocoddyl::SolverFDDP>                       solver;
  std::unique_ptr<crocoddyl::SolverBoxFDDP>                       solver;
  
  int nu;
  int nx;
  
  std::shared_ptr<crocoddyl::ContactModelMultiple> contact_model;

  Eigen::VectorXd              x0;
  std::vector<Eigen::VectorXd> opt_u;  // size T
  std::vector<Eigen::VectorXd> opt_x;  // size T+1
  Eigen::VectorXd              u_cmd0_; // FB + FF
  
  std::vector<Eigen::MatrixXd> prev_Ks_; 
  std::vector<Eigen::VectorXd> prev_xs_, prev_us_;  


  // === ctor ===
  Impl(std::shared_ptr<ModelBuilder> MB, std::shared_ptr<CostBuilder> CB)
  : modelbuilder_(MB),
    costbuilder_(CB),
    models(Horizon)
  {
    // 1) state / actuation / contacts (사전 등록이 되어 있다고 가정)
    // auto state     = modelbuilder_->get_state();
    state_ = modelbuilder_->get_state();
    auto actuation = modelbuilder_->get_act();
    contact_model  = modelbuilder_->get_contact_model();

    // 2) costs
    auto costs = costbuilder_->get_costfunction();

    // 3) x0 (초기화)
    nu = actuation->get_nu();
    nx = state_->get_nx();
    x0 = state_->zero();

    x0[2] = 0.36; // 예시: 베이스 z

    prev_xs_.assign(Horizon + 1, x0);
    prev_us_.resize(Horizon,   Eigen::VectorXd::Zero(nu));
    u_cmd0_ = Eigen::VectorXd::Zero(nu);

    // 4) Differential + Integrated 모델 구성
    const double damping      = 1e-6;  // Mass Matrix의 역행렬 풀 때 regularization term
    const bool   enable_force = true;

    auto diff    = std::make_shared<crocoddyl::DifferentialActionModelContactFwdDynamics>(
                      state_, actuation, contact_model, costs, damping, enable_force);

    std::vector<std::shared_ptr<crocoddyl::ActionModelAbstract>> running_models(Horizon-1);
    auto running  = std::make_shared<crocoddyl::IntegratedActionModelEuler>(diff, dt);
    auto terminal = std::make_shared<crocoddyl::IntegratedActionModelEuler>(diff, 0.0);
    
      //! BoxFDDP Bound
    Eigen::VectorXd u_lb = Eigen::VectorXd::Constant(nu, -60.0);
    Eigen::VectorXd u_ub = Eigen::VectorXd::Constant(nu,  60.0);
    running->set_u_lb(u_lb);  running->set_u_ub(u_ub);
    terminal->set_u_lb(u_lb); terminal->set_u_ub(u_ub);

    for (int i=0;i<Horizon-1;++i) running_models[i] = running;

    // 5) Problem & Solver
    problem = std::make_shared<crocoddyl::ShootingProblem>(x0, running_models, terminal);
    
    // solver  = std::make_unique<crocoddyl::SolverDDP>(problem);
    // solver = std::make_unique<crocoddyl::SolverFDDP>(problem);
    solver = std::make_unique<crocoddyl::SolverBoxFDDP>(problem);

    
    //! Callback Verbose
    // solver->setCallbacks({std::make_shared<crocoddyl::CallbackVerbose>()});
    
    modelbuilder_->set_contact_ref();

  }

    void getLambdaAt(std::size_t k) const {

    auto data_euler = std::dynamic_pointer_cast<crocoddyl::IntegratedActionDataEuler>(
        problem->get_runningDatas()[k]);

    auto data_contact = std::dynamic_pointer_cast<
        crocoddyl::DifferentialActionDataContactFwdDynamics>(data_euler->differential);
    
      auto lam_FL = data_contact->pinocchio.lambda_c.segment<3>(0);
      auto lam_FR = data_contact->pinocchio.lambda_c.segment<3>(3);
      auto lam_RL = data_contact->pinocchio.lambda_c.segment<3>(6);
      auto lam_RR = data_contact->pinocchio.lambda_c.segment<3>(9);

      // cout << "============================== Lambda ===============================" << endl;
      // cout << "FL: " << lam_FL[0] << "  " << lam_FL[1] << "  " << lam_FL[2] << endl; 
      // cout << "FR: " << lam_FR[0] << "  " << lam_FR[1] << "  " << lam_FR[2] << endl; 
      // cout << "RL: " << lam_RL[0] << "  " << lam_RL[1] << "  " << lam_RL[2] << endl;
      // cout << "RR: " << lam_RR[0] << "  " << lam_RR[1] << "  " << lam_RR[2] << endl;


  }

  



  void solve() {
    x0 << modelbuilder_->get_q(), modelbuilder_->get_qd();

      const int T  = problem->get_T();  

    std::vector<Eigen::VectorXd> xs_init(T+1, Eigen::VectorXd::Zero(nx));
    std::vector<Eigen::VectorXd> us_init(T,   Eigen::VectorXd::Zero(nu));
    
    xs_init[0] = x0;

    for (int t = 0; t < T-1; ++t) {
      us_init[t]   = prev_us_[t+1];    // u_{t}   <- u_{t+1}^{prev}
      xs_init[t+1] = prev_xs_[t+2];    // x_{t+1} <- x_{t+1}^{prev} (대충 seed)
    }


    us_init[T-1] = prev_us_.back();    // 마지막은 이전의 마지막으로 채움
    xs_init[T]   = prev_xs_.back();    // terminal도 이전의 마지막으로
    
    
    modelbuilder_->set_contact_ref();
    problem->set_x0(x0);
    solver->solve(xs_init, us_init, /*maxiter=*/50);
    
    // getLambdaAt(0);

    opt_x   = solver->get_xs();
    opt_u   = solver->get_us();
    prev_xs_ = opt_x;
    prev_us_ = opt_u;

    
    const auto& K = solver->get_K();   // RowMajor일 수 있음

    if (opt_x.size() >= 2 && opt_u.size() >= 2 && K.size() >= 2) {
      Eigen::VectorXd dx(state_->get_ndx());
      // 기준이 앞!  dx = x_meas ⊖ x_ref = diff(x_ref, x_meas)
      state_->diff(/*ref=*/opt_x[0], /*meas=*/x0, dx);

      u_cmd0_ = opt_u[0] + Eigen::MatrixXd(K[0]) * dx;

      // cout << "Feedback\n" << dx << endl;
    } else {

      u_cmd0_ = opt_u.front();
    }    

  }

};


DDPSolver::DDPSolver(std::shared_ptr<ModelBuilder> MB, std::shared_ptr<CostBuilder> CB)
: pimpl_(std::make_unique<Impl>(MB, CB)) {}

void DDPSolver::solve() { pimpl_->solve(); }
Eigen::VectorXd DDPSolver::get_x(int){ return pimpl_->opt_x[0]; }
Eigen::VectorXd DDPSolver::get_u(int){ return pimpl_->opt_u[0]; }
Eigen::VectorXd DDPSolver::get_u_cmd(){ return pimpl_->u_cmd0_; }
DDPSolver::~DDPSolver() = default;