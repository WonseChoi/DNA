#include "Yoon_force_control.h"

bool Yoon_force_control::adm_1D_MDK(double Mass, double Damping, double Stiffness)
{
    this->adm_1D_M = Mass;
    this->adm_1D_D = Damping;
    this->adm_1D_K = Stiffness;

    return true;
}
bool Yoon_force_control::adm_1D_init(double Perror_init,double Ferror_init,double Sampling_time)
{
    for(int i=0;i<3;i++)
    {
        this->adm_1D_Perror[i] = Perror_init;
    }

    this->adm_1D_dt = Sampling_time;
    return true;
}

double Yoon_force_control::adm_1D_control(double xd, double Fd, double Fext)
{
    this->adm_1D_Ferror[0] = Fd - Fext;
    // printf("Fext: %f", Fext);

    this->adm_1D_A = 4*this->adm_1D_M - 2*this->adm_1D_dt*this->adm_1D_D + pow(this->adm_1D_dt,2)*this->adm_1D_K;
    this->adm_1D_B = 2*pow(this->adm_1D_dt,2)*this->adm_1D_K - 8*this->adm_1D_M;
    this->adm_1D_C = 4*this->adm_1D_M + 2*this->adm_1D_dt*this->adm_1D_D + pow(this->adm_1D_dt,2)*this->adm_1D_K;

    this->xc = xd + (1/this->adm_1D_C)*(this->adm_1D_B*this->adm_1D_Perror[1] + this->adm_1D_A*this->adm_1D_Perror[2]
    -pow(this->adm_1D_dt,2)*(this->adm_1D_Ferror[0]+2*this->adm_1D_Ferror[1]+this->adm_1D_Ferror[2]));

    //parameter update to past
    this->adm_1D_Perror[0] = xd - this->xc;
    this->adm_1D_Perror[2] = this->adm_1D_Perror[1];
    this->adm_1D_Perror[1] = this->adm_1D_Perror[0];

    this->adm_1D_Ferror[2] = this->adm_1D_Ferror[1];
    this->adm_1D_Ferror[1] = this->adm_1D_Ferror[0];

    // Return the postion output
    // printf("*1*1*1*\n");
    // printf("adm_1D_Ferror[0]: %f \t xc: %f \n", adm_1D_Ferror[0], xc);
    // printf("adm_1D_A: %f \t adm_1D_B: %f \t adm_1D_C: %f\n", adm_1D_A, adm_1D_B, adm_1D_C);
    if (xc > 2500)
    {
        xc = 2500;
    }
    if (xc < -2500)
    {
        xc = -2500;
    }

    return this->xc;
}
