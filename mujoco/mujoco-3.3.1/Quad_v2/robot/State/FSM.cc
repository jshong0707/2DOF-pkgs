#include "FSM.hpp"
#include "Trajectory.hpp"

struct FSM::Impl{
    std::shared_ptr<Trajectory> Traj_;
    Impl(std::shared_ptr<Trajectory> T_)
    :Traj_(std::move(T_))
    {
        
    }
};

FSM::FSM(std::shared_ptr<Trajectory> T_)
:pimpl_(std::make_unique<Impl>( std::move(T_)))
{

}

FSM::~FSM()
{
    
}


std::array<bool,4> FSM::contactschedule()
{
    is_contact = pimpl_->Traj_->FSM();

    return is_contact;
}