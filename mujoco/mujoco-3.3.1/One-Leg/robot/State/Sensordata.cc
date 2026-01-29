#include "Sensordata.hpp"
#include "globals.hpp"


struct Sensordata::Impl
{
    double z_vel = 0;
    double z_pos = 0;
    double Fz = 0;
    Impl()
    {

    }

    double get_z_vel()
    {
        return z_vel;
    }

    double get_z_pos()
    {
        return z_pos;
    }
};


Sensordata::Sensordata()
:pimpl_(std::make_unique<Impl>())
{

}

Sensordata::~Sensordata()
{

}

void Sensordata::get_sensordata(const mjModel* m, mjData* d)
{
    pimpl_->z_vel = d->sensordata[2]; 
    pimpl_->z_pos = d->qpos[0]; 

    mjtNum cf[6];
      mj_contactForce(m, d, 0, cf);
    pimpl_->Fz = cf[0];   

}

double Sensordata::get_z_pos(){return pimpl_->get_z_pos();}
double Sensordata::get_z_vel(){return pimpl_->get_z_vel();}
double Sensordata::get_Fz(){return pimpl_->Fz;}
