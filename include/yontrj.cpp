#include "yontrj.h"

namespace yoon_indy7_traj
{
    void Y_indy7_movj::movj_init(const double init_val, const double final_val, const double target_jacc, const double const_alpha)
    // void Y_indy7_movj::movj_init(const double init_val, const double final_val)
    {


        this->status = 1;
        this->const_alpha = const_alpha;

        this->init_an = init_val;
        this->final_an = final_val;
        this->target_jacc = target_jacc;
        
        this->t_f = sqrt(4*fabs(this->final_an-this->init_an)/this->target_jacc)+const_alpha;
        this->t_b_check = fabs(4*(this->final_an-this->init_an)/pow(this->t_f,2));
        this->y_sign = (this->final_an >= this->init_an) - (this->final_an < this->init_an);


        if(this->t_b_check >= this->target_jacc)
        {
            this->t_b = (this->t_f)/2;
        }
        else
        {
            this->t_b = fabs((this->t_f)/2-sqrt(pow((this->target_jacc)*(this->t_f),2)-4*(this->target_jacc)*fabs(this->final_an-this->init_an))/(2*(this->target_jacc))); 
        }

        this->th_b = this->init_an + (this->y_sign)*(1/2)*(this->target_jacc)*pow(this->t_b,2);
        this->th_fb = (this->t_f - 2*(this->t_b))*this->y_sign*this->target_jacc*this->t_b;
    }

    double Y_indy7_movj::indy7_movj(const int counter, double& out_th)
    {
        // this->t_f = fabs(final_an-init_an)/(this->target_jvel);


        // printf("%f, %f \n",init_an,final_an);


        if(counter*this->sampling_time < this->t_b)
        {
            out_th = this->init_an + this->y_sign*(1/2)*this->target_jacc*pow(counter*this->sampling_time,2);
        }
        else if(counter*this->sampling_time < this->t_f - this->t_b)
        {
            out_th = this->th_b + (counter*this->sampling_time - this->t_b)*this->y_sign*this->target_jacc*this->t_b;
        }
        else
        {
            out_th = this->th_b+this->th_fb + (counter*this->sampling_time - (this->t_f-this->t_b))*this->y_sign*this->target_jacc*this->t_b
             - this->y_sign*(1/2)*this->target_jacc*pow(counter*this->sampling_time-(this->t_f-this->t_b),2);
        }

        if(counter*this->sampling_time >= t_f)
        {
            this->status = -1;
        }
        else
        {
            this->status = 1;
        }
        // printf("%d",status);
        return this->status;

        
    }
}