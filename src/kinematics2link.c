#include "kinematics2link.h"
#include "app_config.h"  /* [Critical] Include this to access sys_config */
#include <math.h>

/* Define Math Constants if not available */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Conversion factor: Degrees to Radians */
static const double DEG_TO_RAD = M_PI / 180.0;

void apply_angle_bias_and_wrap(double *upper_deg,
                               double *lower_deg,
                               double upper_bias_deg,
                               double lower_bias_deg,
                               double upper_rightedge_deg,
                               double lower_rightedge_deg)
{
	///*
	//right_deg is the right edge angle of robot arm.
	double right_upper_deg = upper_rightedge_deg-0.5;
	double right_lower_deg = lower_rightedge_deg-0.5;
	double right_upper_deg_bias = right_upper_deg + upper_bias_deg;
	double right_lower_deg_bias = right_lower_deg + lower_bias_deg;
    *upper_deg = -*upper_deg + upper_bias_deg;
    *lower_deg =  *lower_deg + lower_bias_deg;
    if(upper_bias_deg != 0 && lower_bias_deg != 0){
        if(-360 < right_upper_deg && right_upper_deg < -120){
        }
        else if(-120 <= right_upper_deg && right_upper_deg <= -44.523){
        	if (*upper_deg < right_upper_deg_bias) *upper_deg += 360.0;
        }
        else{
        	if (*upper_deg > right_upper_deg_bias) *upper_deg -= 360.0;
        }
        if(0<= right_lower_deg && right_lower_deg <= 120){
        }
        else if(120 < right_lower_deg && right_lower_deg <= 164.478){
        	if (*lower_deg < right_lower_deg_bias) *lower_deg += 360.0;
        }
        else{
        	if (*lower_deg > right_lower_deg_bias) *lower_deg -= 360.0;
        }
    }


//*/

}

void apply_angle_bias_and_wrap_train(double *upper_deg,
                               double *lower_deg,
                               double *previous_upper_deg,
                               double *previous_lower_deg,
                               double upper_bias_deg,
                               double lower_bias_deg)
{

    /* Apply bias adjustments */
	static double lower_adjust_deg = 0;
	static double upper_adjust_deg = 0;
	static int init_low  = 0;
	if(init_low == 0){
		if(*lower_deg < 180) lower_adjust_deg = 360;
		else lower_adjust_deg = 0;
		if(*upper_deg)
		init_low++;
	}
	//lower_adjust_deg = 360;
	if((*lower_deg - * previous_lower_deg)  < -300){lower_adjust_deg = 360;}
	if((*lower_deg - * previous_lower_deg)  > 300){lower_adjust_deg = 0;}

	if((*upper_deg - * previous_upper_deg)  < -300){upper_adjust_deg = 0;}
	if((*upper_deg - * previous_upper_deg)  > 300){upper_adjust_deg = -360;}
	*previous_upper_deg = *upper_deg;
	*previous_lower_deg = *lower_deg;

    *upper_deg =  -1*(*upper_deg + upper_adjust_deg) + upper_bias_deg;
    //*upper_deg =  *upper_deg + upper_bias_deg;
    *lower_deg =  *lower_deg + lower_bias_deg + lower_adjust_deg;

    if (*upper_deg > 335) *upper_deg -= 360.0;
    //if (*lower_deg > 360.0) *lower_deg -= 360.0;
}

void compute_kinematics_2link(double upper_deg,
                              double lower_deg,
                              double upper_deg_s,
                              double lower_deg_s,
                              double link_m,
                              double *pos_x, double *pos_y,
                              double *vel_x, double *vel_y)
{
    /* Use the constant variable instead of raw numbers */
    const double u = upper_deg * DEG_TO_RAD;
    const double l = lower_deg * DEG_TO_RAD;
    const double ud = upper_deg_s * DEG_TO_RAD;
    const double ld = lower_deg_s * DEG_TO_RAD;

    *vel_x = -link_m * sin(u) * ud - link_m * sin(l) * ld;
    *vel_y =  link_m * cos(u) * ud + link_m * cos(l) * ld;

    *pos_x = link_m * cos(u) + link_m * cos(l);
    *pos_y = link_m * sin(u) + link_m * sin(l);
}

void compute_torques_and_volts(double fx, double fy,
                               double upper_deg,
                               double lower_deg,
                               double link_m,
                               double *tau_upper,
                               double *tau_lower,
                               double *volt_upper,
                               double *volt_lower)
{
    const double u = upper_deg * DEG_TO_RAD;
    const double l = lower_deg * DEG_TO_RAD;


    /* 1. Force -> Torque (Jacobian Transpose) */
    *tau_upper = fx * (-sin(u) * link_m) + fy * (cos(u) * link_m);
    *tau_lower = fx * (-sin(l) * link_m) + fy * (cos(l) * link_m);
//    *tau_upper = 0.01;
//    *tau_lower = 0.0;

    /* * 2. Torque -> Voltage (Point 10 Fix)
     * Replaced magic numbers (1.2, 35.9, 10000) with config variables.
     */
    double motor_factor = sys_config.motor_torque_constant * sys_config.motor_gear_ratio;

    /* Avoid division by zero */
    if (motor_factor < 0.00001) motor_factor = 1.0;

    double conversion_gain = sys_config.motor_driver_gain / motor_factor;

    *volt_upper = conversion_gain * (*tau_upper);
    *volt_lower = -conversion_gain * (*tau_lower);


}
