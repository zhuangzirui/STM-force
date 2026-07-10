#ifndef KINEMATICS2LINK_H
#define KINEMATICS2LINK_H

#include "app_config.h"

void apply_angle_bias_and_wrap(double *upper_deg,
                               double *lower_deg,
                               double upper_bias_deg,
                               double lower_bias_deg,
                               double upper_rightedge_deg,
                               double lower_rightedge_deg);

void apply_angle_bias_and_wrap_train(double *upper_deg,
                               double *lower_deg,
                               double *previous_upper_deg,
                               double *previous_lower_deg,
                               double upper_bias_deg,
                               double lower_bias_deg);

void compute_kinematics_2link(double upper_deg,
                              double lower_deg,
                              double upper_deg_s,
                              double lower_deg_s,
                              double link_m,
                              double *pos_x, double *pos_y,
                              double *vel_x, double *vel_y);

void compute_torques_and_volts(double fx, double fy,
                               double upper_deg,
                               double lower_deg,
                               double link_m,
                               double *tau_upper,
                               double *tau_lower,
                               double *volt_upper,
                               double *volt_lower);

#endif /* KINEMATICS2LINK_H */
