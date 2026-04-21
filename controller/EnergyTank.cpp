#include "EnergyTank.h"
#include <algorithm> 
#include <iostream>

EnergyTank::EnergyTank() {
    T = 0.0;
    U_total = 0.0;
}

void EnergyTank::init(const BaseParam& params_in) {
    params = params_in;
    E_tank = params.E_tank_initial;
    
    lambda_prev = 1.0;
    lambda_init = 1.0;
    lambda = 1.0;   
    
    beta = 1.0;     
    gamma = 1.0;    
    
    P_task = 0.0;
    P_task_prime = 0.0;
    P_motion = 0.0;
    
    k = 1.0;
    j = 1.0;
    
    F_k_final = Eigen::VectorXd::Zero(params.task_dof);
    F_b_final = Eigen::VectorXd::Zero(params.task_dof);
}

void EnergyTank::update(const ControlState& state) {
    
    // =========================================================================
    // Step 0: Calculate Cartesian Spatial Error (tilde_x)
    // tilde_x = [ p_act - p_ref ; log3(R_act * R_ref^T) ]
    // =========================================================================
    Eigen::VectorXd tilde_x = Eigen::VectorXd::Zero(params.task_dof);
    Eigen::VectorXd dot_tilde_x = state.v_x - state.v_r;
    Eigen::Vector3d delta_pos = state.p_x.translation() - state.p_r.translation();

    if (params.task_dof >= 3) {
        tilde_x.head<3>() = delta_pos;
    }
    if (params.task_dof == 6) {
        // Computes orientation error flawlessly avoiding gimbal lock
        Eigen::Vector3d delta_ori = MathPre::log3(state.p_x.rotation() * state.p_r.rotation().transpose());
        tilde_x.tail<3>() = delta_ori;
    }

    // =========================================================================
    // Step 1: Compute Nominal Forces and Energy
    // F_k = -K * tilde_x
    // F_b = -B * dot_tilde_x
    // =========================================================================
    Eigen::VectorXd F_k_nom = -params.K_T * tilde_x;
    Eigen::VectorXd F_b_nom = -params.B_T * dot_tilde_x; 

    double T_total = 0.5 * state.u_x.dot(params.M * state.u_x);
    
    // U_total = -1/2 * (tilde_x)^T * F_k_nom
    double U_nom = -0.5 * tilde_x.dot(F_k_nom); 
    
    double E_total_nom = T_total + U_nom;

    // =========================================================================
    // Step 2: Initial Energy Scaling (Eq. 9)
    // =========================================================================
    if (E_total_nom <= params.E_total_max) {
        lambda_init = 1.0;
    } else if (T_total >= params.E_total_max) {
        lambda_init = 0.0;
    } else {
        if (U_nom > 1e-6) {
            lambda_init = (params.E_total_max - T_total) / U_nom;
        } else {
            lambda_init = 0.0;
        }
    }

    // =========================================================================
    // Step 3: Compute P_task and Valve Flags (Eq. 12 & Eq. 13)
    // P_task = -F_k^T * twist
    // =========================================================================
    Eigen::VectorXd F_k_init = lambda_init * F_k_nom; 
    P_task = -F_k_init.dot(state.v_x);

    k = (P_task <= 0.0 && E_tank <= params.E_tank_min) ? 0.0 : 1.0;
    j = (P_task >= 0.0 && E_tank >= params.E_tank_max) ? 0.0 : 1.0;

    // =========================================================================
    // Step 4: Power Flow Limit (gamma) and Regulated Task Power (Eq. 14, 15)
    // =========================================================================
    gamma = 1.0;
    if (k != 0.0 && P_task < params.P_tank_min) { 
        gamma = params.P_tank_min / P_task;
    }

    P_task_prime = (P_task <= 0.0) ? (gamma * k * P_task) : (j * P_task);

    // =========================================================================
    // Step 5: Final Energy Scaling (Eq. 16)
    // =========================================================================
    if (E_total_nom <= params.E_total_max && k != 0.0) {
        lambda = 1.0;
    } else if (T_total >= params.E_total_max) {
        lambda = 0.0;
    } else if (k == 0.0 && P_task_prime <= 0.0) {
        lambda = lambda_prev; 
    } else {
        if (U_nom > 1e-6) {
            lambda = (params.E_total_max - T_total) / U_nom;
        } else {
            lambda = 0.0;
        }
    }
    
    lambda = std::clamp(lambda, 0.0, 1.0);
    lambda_prev = lambda;

    // =========================================================================
    // Step 6: Tank Integration & Save Final Forces
    // =========================================================================
    E_tank += P_task_prime * params.dt;
    E_tank = std::clamp(E_tank, params.E_tank_min, params.E_tank_max);

    this->F_k_final = lambda * F_k_nom;
    this->F_b_final = F_b_nom;
    
    this->T = T_total;
    this->U_total = -0.5 * tilde_x.dot(this->F_k_final);

    // =========================================================================
    // Step 7: Global Robot Power Regulation (Eq. 21, Eq. 22)
    // P_robot = (gamma * F_k + F_b)^T * twist
    // =========================================================================
    this->P_robot_nom = (gamma * this->F_k_final + this->F_b_final).dot(state.v_x);

    if (P_robot_nom <= params.P_motion_max) {
        beta = 1.0;
    } else {
        // Denominator: -F_b^T * twist
        this->denominator = -this->F_b_final.dot(state.v_x);
        
        if (denominator > 1e-6) {
            double numerator = (gamma * this->F_k_final).dot(state.v_x) - params.P_motion_max;
            beta = numerator / denominator;
        } else {
            beta = 1.0; 
        }
    }

    // Save actual applied power for logging
    P_motion = (gamma * this->F_k_final + beta * this->F_b_final).dot(state.v_x);
}