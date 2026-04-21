#include "TBAController.h"
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp> 
#include <Eigen/SVD> 
#include <iostream>

TBAController::TBAController() {}

void TBAController::init(const BaseParam& params, ControlState& state) {
    params_ = params;
    
    b_xs_prv = Eigen::VectorXd::Zero(params.nv);
    
    state.q_x = state.q_s;
    state.u_x = state.u_s;
    state.p_x = state.p_s;
    state.p_x_prv = state.p_s;

    state.v_x = state.v_s;
    state.v_x_prv = state.v_s;

    q_x_star = Eigen::VectorXd::Zero(params.nv);
    u_x_star = Eigen::VectorXd::Zero(params.nv);
    std::cout << "[DEBUG] TBAController Initialized." << std::endl;
}


// Paper Eq. 36a - 36n: Compute Dual-Proxy System (TwoProxies)
void TBAController::computeTwoProxies(ControlState& state) {
    // 36a - 36d: Extract Jacobian matrix and its time derivative
    Eigen::MatrixXd J_s = MathPre::jacobian(state.model, *state.data_ptr, state.q_s, state.EE_FRAME_ID);
    Eigen::MatrixXd J_x_prv = MathPre::jacobian(state.model, *state.data_ptr, state.q_x_prv, state.EE_FRAME_ID);
    Eigen::MatrixXd H_x_prv = MathPre::jacobiansTimeVariation(state.model, *state.data_ptr, state.q_x_prv, state.u_x_prv, state.EE_FRAME_ID);
    Eigen::MatrixXd J_tilde_x = J_x_prv + params_.dt * H_x_prv;
    
    // Compute M^{-h} (The paper assumes M is diagonal positive-definite; here Cholesky decomposition is used for generality)
    Eigen::MatrixXd M_inv_h = params_.M.llt().matrixL().solve(Eigen::MatrixXd::Identity(params_.nv, params_.nv));
    
    // 36e & 36f: Inertia projection matrices C_T and C_J
    Eigen::MatrixXd C_T = M_inv_h * J_s.transpose() * (params_.M_T + params_.dt * params_.B_T) * J_tilde_x;
    Eigen::MatrixXd C_J = M_inv_h * (params_.M + params_.dt * params_.B);
    
    // Task-space error: Decoupled translation + pinocchio::log3 for rotation
    Eigen::VectorXd err_p = Eigen::VectorXd::Zero(6);
    err_p.head<3>() = state.p_r.translation() - state.p_x_prv.translation();
    err_p.tail<3>() = MathPre::log3(state.p_r.rotation() * state.p_x_prv.rotation().transpose());
    Eigen::VectorXd f_re = params_.M_T * state.a_r + params_.B_T * state.v_r + MathPre::sat3(params_.F_T, params_.K_T * err_p);
    
    // 36h: Joint-space reference elastic force
    Eigen::VectorXd err_q = state.q_r - state.q_x_prv;
    Eigen::VectorXd tau_re = params_.M * state.aq_r + params_.B * state.u_r + MathPre::sat1(params_.F, params_.K * err_q);
    
    // 36i & 36j: Bias force vectors
    // Note: state.tau_ext is the pure external contact force with gravity stripped away (corresponds to tau_s in the paper)
    Eigen::VectorXd b_T = M_inv_h * (J_s.transpose() * (-params_.B_T * state.v_x_prv - (params_.M_T + params_.dt * params_.B_T) * H_x_prv * state.u_x_prv + state.f_r + f_re) + state.tau_ext);
    Eigen::VectorXd b_J = M_inv_h * (-params_.B * state.u_x_prv + tau_re + state.tau_ext);
    
    // 36k & 36l: Lexicographic minimization solution (using continualized pseudoinverse)
    Eigen::MatrixXd C_J_inv = C_J.inverse();
    Eigen::MatrixXd C_TJ = C_T * C_J_inv;
    Eigen::MatrixXd C_TJ_pinv = MathPre::continualizedPseudoInverse(C_TJ, 0.03); 
    Eigen::MatrixXd I_n = Eigen::MatrixXd::Identity(params_.num_dof, params_.num_dof);
    
    Eigen::VectorXd alpha_x_star = C_J_inv * C_TJ_pinv * b_T + C_J_inv * (I_n - C_TJ_pinv * C_TJ) * b_J;
    
    // 36m & 36n: Euler integration to obtain preliminary proxy velocity and position
    u_x_star = state.u_x_prv + params_.dt * alpha_x_star;
    q_x_star = state.q_x_prv + params_.dt * u_x_star;
}

// Paper Eq. 16a - 16e: Saturated Position Controller (SatPosCtrl)
Eigen::VectorXd TBAController::computeSatPosCtrl(ControlState& state) {
    // 16a: Theoretical base torque
    Eigen::VectorXd term1 = (state.u_s - (state.q_s - state.q_x_prv) / params_.dt);
    Eigen::VectorXd tau_m_star_star = (params_.L_c.array() * b_xs_prv.array()) - (params_.B_c.array() * term1.array());
    
    // 16b: Preliminary PID command torque
    Eigen::VectorXd tau_m_star = ((params_.K_c.array() + params_.B_c.array() / params_.dt + params_.L_c.array() * params_.dt) * (q_x_star - state.q_s).array()) + tau_m_star_star.array();
    
    // 16c & 16d: Physical hard truncation (Normal-cone operator)
    Eigen::VectorXd tau_m(params_.num_dof);
    for(int i = 0; i < params_.num_dof; ++i) {
        tau_m(i) = std::clamp(tau_m_star(i), -params_.F_c(i), params_.F_c(i));
    }
    
    // 16e: Close the algebraic loop, reversely correct the safe proxy position (prevents integral wind-up)
    Eigen::VectorXd denominator = params_.B_c.array() / params_.dt + params_.K_c.array() + params_.L_c.array() * params_.dt;
    state.q_x = state.q_s.array() + (tau_m.array() - tau_m_star_star.array()) / denominator.array();
    
    return tau_m;
}

// Paper Eq. 18a - 18g: Main controller loop
Eigen::VectorXd TBAController::update(ControlState& state) {
    // ==========================================================
    // 0. Extract pure external contact force (remove gravity and friction deadband)
    // ==========================================================
    Eigen::VectorXd tau_dyn = - MathPre::computeGravity(state.model, *state.data_ptr, state.q_s);
    Eigen::VectorXd tau_ext_raw = state.tau_s - tau_dyn;
    for (int i = 0; i < params_.num_dof; ++i) {
        double deadband = (i < 4) ? 2.5 : 0.8; 
        if (std::abs(tau_ext_raw(i)) < deadband) {
            state.tau_ext(i) = 0.0; 
        } else {
            state.tau_ext(i) = tau_ext_raw(i) - (tau_ext_raw(i) > 0 ? deadband : -deadband);
        }
    }

    // ==========================================================
    // 1. Eq 18a: Compute unconstrained desired proxy states
    // ==========================================================
    computeTwoProxies(state);
    
    // ==========================================================
    // 2. Eq 18b: Physical saturation truncation and position correction
    // ==========================================================
    Eigen::VectorXd tau_m = computeSatPosCtrl(state);
    
    // ==========================================================
    // 3. Eq 18c & 18d: Proxy velocity inverse computation and error integration
    // ==========================================================
    state.u_x = (state.q_x - state.q_x_prv) / params_.dt;
    Eigen::VectorXd b_xs = b_xs_prv + params_.dt * (state.q_x - state.q_s);
    
    // ==========================================================
    // 4. Eq 18e & 19: Velocity projection (maintain vector direction, only scale magnitude to prevent injecting virtual kinetic energy)
    // ==========================================================
    double dot_star = u_x_star.dot(u_x_star);
    if (dot_star > 1e-12) {
        double ratio = u_x_star.dot(state.u_x) / dot_star;
        ratio = std::clamp(ratio, 0.0, 1.0);
        state.u_x = ratio * u_x_star;
    } else {
        state.u_x.setZero();
    }
    
    // ==========================================================
    // 5. Eq 18f & 18g: Task-space variable update (forward kinematics mapping)
    // ==========================================================
    state.p_x = MathPre::getFramePose(state.model, *state.data_ptr, state.q_x, state.EE_FRAME_ID);
    state.p_s = MathPre::getFramePose(state.model, *state.data_ptr, state.q_s, state.EE_FRAME_ID);
    
    Eigen::MatrixXd J_x = MathPre::jacobian(state.model, *state.data_ptr, state.q_x, state.EE_FRAME_ID);
    state.v_x = J_x * state.u_x;
    
    // ==========================================================
    // 6. Save states for the next frame (corresponds to prv)
    // ==========================================================
    state.q_x_prv = state.q_x;
    state.u_x_prv = state.u_x;
    b_xs_prv = b_xs;
    state.p_x_prv = state.p_x;
    state.v_x_prv = state.v_x;
    
    // ==========================================================
    // 7. Send final command to motors
    // ==========================================================
    // The command actually received by the low-level servo needs to add gravity compensation
    state.tau = tau_m - tau_dyn;
    
    return state.tau;
}