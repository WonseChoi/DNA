#include <stdio.h>
#include <iostream>
#include <eigen3/Eigen/Eigen>
#include <eigen3/Eigen/Dense>
#include <cmath>


namespace yoon_indy7_traj
{
    class Y_indy7_movj
    {

        double sampling_time = 0.001;
        // double const_alpha;
        double status;
        
        private:
            double t_b, t_f, t_b_check;
            double y_sign, th_b, th_fb;
            double init_an, final_an;
        public:

            double const_alpha; // private(original)
            double target_jvel = 0.20; // rad/s
            double target_jacc = 0.25; // rad/s^2
            void movj_init(const double init_val, const double final_val, const double target_jacc, const double const_alpha);
            // void movj_init(const double init_val, const double final_val);
            
            double indy7_movj(const int counter, double& out_th);
    };
}