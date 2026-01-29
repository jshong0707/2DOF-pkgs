#include "NetworkController.hpp"
#include <array>
#include "filter.hpp"

using namespace Eigen;

struct NetworkController::Impl {

    std::shared_ptr<filter>     filter_;

    Vector2d tau_delan = Vector2d::Zero();
    Vector2d dhat = Vector2d::Zero();
    Vector2d dhat_old = Vector2d::Zero();  
    Vector2d dhat_LPF = Vector2d::Zero();
    Vector2d dhat_LPF_old = Vector2d::Zero();  
      
    Vector2d lhs_dob = Vector2d::Zero();
    Vector2d lhs_dob_old = Vector2d::Zero();
    Vector2d lhs_dob_LPF_1 = Vector2d::Zero();
    Vector2d lhs_dob_LPF_1_old = Vector2d::Zero();
    Vector2d lhs_dob_LPF_2 = Vector2d::Zero();
    Vector2d lhs_dob_LPF_2_old = Vector2d::Zero();
    Vector2d F_ext = Vector2d::Zero();


    Impl()
        :filter_(std::make_unique<filter>())
        { 

        }

    Vector2d DeLaN_DOB(Vector2d& ctrl_input)
    {

        lhs_dob = ctrl_input;
        lhs_dob_old = lhs_dob;
        lhs_dob_LPF_1_old = lhs_dob_LPF_1;
        lhs_dob_LPF_2_old = lhs_dob_LPF_2;
        dhat_old = dhat;
        dhat_LPF_old = dhat_LPF;

        // std::cout << ctrl_input[0] << "  " << ctrl_input[1] << std::endl;
        F_ext = tau_delan - ctrl_input;

        for(int i = 0; i < 2; i++)
        {
            lhs_dob_LPF_1[i] = filter_->lowpassfilter(lhs_dob[i], lhs_dob_old[i], lhs_dob_LPF_1_old[i], 100);        
            lhs_dob_LPF_2[i] = filter_->lowpassfilter(lhs_dob_LPF_1[i], lhs_dob_LPF_1_old[i], lhs_dob_LPF_2_old[i], 50);        
        }
            dhat = tau_delan - lhs_dob_LPF_2;

        for(int i = 0; i < 2; i++)
        {
            dhat_LPF[i] = filter_->lowpassfilter(dhat[i], dhat_old[i], dhat_LPF_old[i], 12);
        }

        return dhat_LPF;
    }

};





NetworkController::NetworkController() 
: pimpl_(std::make_unique<Impl>()){}

NetworkController::~NetworkController() = default;


void NetworkController::get_tau_delan(const std::array<double, DOF>& tau)
{pimpl_->tau_delan << tau[0], tau[1];}

Vector2d NetworkController::DeLaN_DOB(Vector2d& ctrl_input)
{
    return pimpl_->DeLaN_DOB(ctrl_input);
}

Vector2d NetworkController::get_dhat()
{
    return pimpl_->dhat;
}