#include "CostBuilder.hpp"

#include "ModelBuilder.hpp"
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <crocoddyl/multibody/residuals/contact-force.hpp>
#include <crocoddyl/multibody/residuals/contact-friction-cone.hpp>
#include <crocoddyl/multibody/friction-cone.hpp>
#include <crocoddyl/core/activations/quadratic-barrier.hpp> 
#include <crocoddyl/multibody/residuals/frame-velocity.hpp>
#include <crocoddyl/multibody/residuals/frame-placement.hpp>

#include <pinocchio/spatial/se3.hpp>    // pinocchio::SE3
#include <pinocchio/spatial/motion.hpp> // pinocchio::Motion

struct CostBuilder::Impl{

    shared_ptr<ModelBuilder> modelbuilder_;
    shared_ptr<crocoddyl::StateMultibody> state_;
    shared_ptr<crocoddyl::CostModelSum> costs;
    map<string, boost::shared_ptr<crocoddyl::CostItem>> costs_map;
    Eigen::VectorXd xref0;
    // Eigen::VectorXd xref;
    shared_ptr<crocoddyl::ResidualModelState> res_x;
    shared_ptr<crocoddyl::ResidualModelFramePlacement> res_p;
    shared_ptr<crocoddyl::ResidualModelFrameVelocity> res_v;
    shared_ptr<crocoddyl::ResidualModelControl> res_u;
    shared_ptr<crocoddyl::ResidualModelContactForce> res_lambda;
    
    double nu;
    double t;

    double fz_star = 17 * 9.81 / 4.0;
    pinocchio::Force Fref;
    

    Impl(shared_ptr<ModelBuilder> MB)
        : modelbuilder_(MB)
    {
        state_ = modelbuilder_->get_state();
        nu = modelbuilder_->get_nu();

        xref0 = state_->zero();
        xref0[2] = 0.36;

        Fref = pinocchio::Force::Zero();

        //! Debugging
        //! 
        Fref.linear()[2] = fz_star;
        costs = make_shared<crocoddyl::CostModelSum>(state_, nu);
        
    //* State Weighting setup
        // res_x = make_shared<crocoddyl::ResidualModelState>(state_, xref0, nu);
        
        // Eigen::VectorXd Wx = Eigen::VectorXd::Ones(state_->get_ndx()) * 1;
        // auto W_x = make_shared<crocoddyl::ActivationModelWeightedQuad>(Wx);

        // costs->addCost("1. State Error", make_shared<crocoddyl::CostModelResidual>(state_, W_x, res_x), 10.0);// xref(state_->get_nx());
        
        //! Debugging
            Eigen::Vector3d p_des(0.0, 0.0, 0.3536);
            Eigen::Matrix3d R_des = Eigen::Matrix3d::Identity();
            pinocchio::SE3 T_ref(R_des, p_des);

            res_p = make_shared<crocoddyl::ResidualModelFramePlacement>(state_, modelbuilder_->get_frame_id("imu_link"), T_ref, nu);
            Eigen::VectorXd Wp = Eigen::VectorXd::Ones(6); 
            Wp<< 5, 3, 2, 1, 1, 1;
            auto W_p = make_shared<crocoddyl::ActivationModelWeightedQuad>(Wp);
            costs->addCost("1. State Error (Position)", make_shared<crocoddyl::CostModelResidual>(state_, W_p, res_p), 500.0);


            pinocchio::Motion V_ref = pinocchio::Motion::Zero(); // 목표 속도 0
            
            res_v = make_shared<crocoddyl::ResidualModelFrameVelocity>(state_, modelbuilder_->get_frame_id("imu_link"), V_ref, pinocchio::LOCAL_WORLD_ALIGNED, nu);
            Eigen::VectorXd Wv = Eigen::VectorXd::Ones(6); 
            // Wv << 1, 1, 1, 1, 1, 1;
            auto W_v = make_shared<crocoddyl::ActivationModelWeightedQuad>(Wv);
            costs->addCost("1. State Error (Velocity)", make_shared<crocoddyl::CostModelResidual>(state_, W_v, res_v), 1.0);


    //* Input Weighting setup
        res_u = make_shared<crocoddyl::ResidualModelControl>(state_, nu);
        Eigen::VectorXd Wu = Eigen::VectorXd::Ones(nu); 
        auto W_u = make_shared<crocoddyl::ActivationModelWeightedQuad>(Wu);

        costs->addCost("2. Input", make_shared<crocoddyl::CostModelResidual>(state_, W_u, res_u), 0.01);

        // // Motor Torque Bound
        // Eigen::VectorXd u_max = VectorXd::Ones(12) * 60 ;  
        // auto act_u_box = std::make_shared<crocoddyl::ActivationModelQuadraticBarrier>(
        // crocoddyl::ActivationBounds(-u_max, u_max));
        // auto res_u = std::make_shared<crocoddyl::ResidualModelControl>(state_, nu);
        // costs->addCost("2. Input Bound",
        // std::make_shared<crocoddyl::CostModelResidual>(state_, act_u_box, res_u), 0.01);

    //* Contact Force Weighting setup
        std::size_t nc = 3; // 3D contact forced
        auto res_lambda_FL = std::make_shared<crocoddyl::ResidualModelContactForce>(state_, modelbuilder_->get_frame_id("FL_foot"), Fref, nc, nu, true);
        auto res_lambda_FR = std::make_shared<crocoddyl::ResidualModelContactForce>(state_, modelbuilder_->get_frame_id("FR_foot"), Fref, nc, nu, true);
        auto res_lambda_RL = std::make_shared<crocoddyl::ResidualModelContactForce>(state_, modelbuilder_->get_frame_id("RL_foot"), Fref, nc, nu, true);
        auto res_lambda_RR = std::make_shared<crocoddyl::ResidualModelContactForce>(state_, modelbuilder_->get_frame_id("RR_foot"), Fref, nc, nu, true);
        Eigen::VectorXd Wlambda = Eigen::VectorXd::Ones(nc); // 제어 입력 가중치 증가
        auto W_lambda = make_shared<crocoddyl::ActivationModelWeightedQuad>(Wlambda);
        
        const std::size_t nr_FL = res_lambda_FL->get_nr();
        

        costs->addCost("3. Contact_Force_FL", std::make_shared<crocoddyl::CostModelResidual>(state_, W_lambda , res_lambda_FL), 0.01);
        costs->addCost("3. Contact_Force_FR", std::make_shared<crocoddyl::CostModelResidual>(state_, W_lambda , res_lambda_FR), 0.01);
        costs->addCost("3. Contact_Force_RL", std::make_shared<crocoddyl::CostModelResidual>(state_, W_lambda , res_lambda_RL), 0.01);
        costs->addCost("3. Contact_Force_RR", std::make_shared<crocoddyl::CostModelResidual>(state_, W_lambda , res_lambda_RR), 0.01);

        //! Debugging: Contact Force를 Cost에 추가하니 날라가는 현상이 초반에 사라짐 <- 아닌 듯, 
        //! Debugging: Baumgarte gain이 너무 높았던듯. 게인이 높으면 안미끄러지기 위한 force를 크게 만들어 냄.

    //* Friction Constraint
        Matrix3d R = Matrix3d::Identity();

        auto cone = std::make_shared<crocoddyl::FrictionCone>(R, 0.6, 4, false);
        auto act = std::make_shared<crocoddyl::ActivationModelQuadraticBarrier>(crocoddyl::ActivationBounds(cone->get_lb(), cone->get_ub()));
        auto res_fc_FL = std::make_shared<crocoddyl::ResidualModelContactFrictionCone>(state_, modelbuilder_->get_frame_id("FL_foot"), *cone, /*nu=*/nu);
        auto res_fc_FR = std::make_shared<crocoddyl::ResidualModelContactFrictionCone>(state_, modelbuilder_->get_frame_id("FR_foot"), *cone, /*nu=*/nu);
        auto res_fc_RL = std::make_shared<crocoddyl::ResidualModelContactFrictionCone>(state_, modelbuilder_->get_frame_id("RL_foot"), *cone, /*nu=*/nu);
        auto res_fc_RR = std::make_shared<crocoddyl::ResidualModelContactFrictionCone>(state_, modelbuilder_->get_frame_id("RR_foot"), *cone, /*nu=*/nu);

        costs->addCost("4. Friction_FL", std::make_shared<crocoddyl::CostModelResidual>(state_, act, res_fc_FL), 0.1);
        costs->addCost("4. Friction_FR", std::make_shared<crocoddyl::CostModelResidual>(state_, act, res_fc_FR), 0.1);
        costs->addCost("4. Friction_RL", std::make_shared<crocoddyl::CostModelResidual>(state_, act, res_fc_RL), 0.1);
        costs->addCost("4. Friction_RR", std::make_shared<crocoddyl::CostModelResidual>(state_, act, res_fc_RR), 0.1);

        
    }   



};




CostBuilder::CostBuilder(shared_ptr<ModelBuilder> ModelBuilder_)
    : pimpl_(make_unique<Impl>(ModelBuilder_))
{}

CostBuilder::~CostBuilder() = default;

void CostBuilder::set_des_motion(double t)
{
    pimpl_->t = t;

    Eigen::Vector3d p_des(0.0, 0.0, 0.3536);
    p_des[0] = 0.05*cos(1*t);
    p_des[2] = 0.3536 +0.1*cos(1*t);
    Eigen::Matrix3d R_des = Eigen::Matrix3d::Identity();
    pinocchio::SE3 T_ref(R_des, p_des);
    
    pimpl_->res_p->set_reference(T_ref);
    

}

shared_ptr<crocoddyl::CostModelSum> CostBuilder::get_costfunction()
{    
    cout << " =============================== Cost function ===============================" << endl;
    cout << *(pimpl_->costs) << endl;
    return pimpl_->costs;
}