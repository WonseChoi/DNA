#include <stdio.h>
#include <cmath>

#define PI 3.141592


class Yoon_force_control
{
    private:
         /* For 1D_admittance control parameters */
        double adm_1D_Perror[3] = {0,}; // Position error
        double adm_1D_Ferror[3] = {0,}; // Force error
        double adm_1D_M = 1;
        double adm_1D_D = 1;
        double adm_1D_K = 0;
        double adm_1D_A,adm_1D_B,adm_1D_C;
        double adm_1D_dt;
    
    public:
        double xc; // output of admittance control

        Yoon_force_control() {}
        ~Yoon_force_control() {}
      
        bool adm_1D_MDK(double Mass, double Damping, double Stiffness);
        bool adm_1D_init(double Perror_init,double Ferror_init,double Sampling_time);
        double adm_1D_control(double xd, double Fd, double Fext);

};

