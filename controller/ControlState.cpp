#include "ControlState.h"
#include <iostream>
#include "MathPre.hpp"

#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

ControlState::ControlState() { 
    EE_FRAME_ID = 0;
    is_tracking = false;
}

// =========================================================================
// 1. URDF Loading (Retained from original)
// =========================================================================
bool ControlState::loadUrdf(const std::string& urdf_path, const std::string& frame_name) {
    try {
        pinocchio::urdf::buildModel(urdf_path, model);
        data_ptr = std::make_unique<pinocchio::Data>(model);
        
        if (model.existFrame(frame_name)) {
            EE_FRAME_ID = model.getFrameId(frame_name);
            std::cout << "[ControlState] URDF Loaded. Frame ID: " << EE_FRAME_ID << std::endl;
        } else {
            EE_FRAME_ID = 0; 
        }
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[ControlState] URDF Load Error: " << e.what() << std::endl;
        return false;
    }
}

// =========================================================================
// 2. Joint Angle Unwrapping (Retained from original)
// =========================================================================
Eigen::VectorXd ControlState::unwrapJointAngles(const Eigen::VectorXd& q_raw, const Eigen::VectorXd& q_prev) {
    Eigen::VectorXd q_unwrapped(q_raw.size());
    
    for (int i = 0; i < q_raw.size(); ++i) {
        // 1. Calculate raw difference
        double diff = q_raw(i) - q_prev(i);
        
        // 2. Obtain the shortest path deviation in [-PI, PI] utilizing the periodicity of atan2(sin, cos)
        double shortest_diff = std::atan2(std::sin(diff), std::cos(diff));
        
        // 3. Accumulate to the historical continuous state
        q_unwrapped(i) = q_prev(i) + shortest_diff;
    }
    
    return q_unwrapped;
}

// =========================================================================
// 3. Initialization with SE(3) Pose
// =========================================================================
void ControlState::init(const BaseParam& params, const Eigen::VectorXd& initial_q) {
    int n = params.num_dof;
    int m = params.task_dof;

    if (!this->loadUrdf(params.urdf_path, params.ee_frame_name)) {
        std::cerr << "[ControlState] FATAL: Could not load URDF or find Frame: " << params.ee_frame_name << std::endl;
        return;
    }
    
    q_s = initial_q;
    u_s = Eigen::VectorXd::Zero(n);
    v_s = Eigen::VectorXd::Zero(m);

    v_r = Eigen::VectorXd::Zero(m);
    a_r = Eigen::VectorXd::Zero(m);
    
    J = Eigen::MatrixXd::Zero(m, n);
    J_T = Eigen::MatrixXd::Zero(n, m);

    tau_s = Eigen::VectorXd::Zero(n);
    tau = Eigen::VectorXd::Zero(n);
    tau_ext = Eigen::VectorXd::Zero(n);
    f_s = Eigen::VectorXd::Zero(m);

    q_r = initial_q;
    u_r = Eigen::VectorXd::Zero(n);
    aq_r = Eigen::VectorXd::Zero(n);
    
    v_r = Eigen::VectorXd::Zero(m);
    a_r = Eigen::VectorXd::Zero(m); 
    
    f_r = Eigen::VectorXd::Zero(m);
    f_r1 = Eigen::VectorXd::Zero(m);
    f_r2 = Eigen::VectorXd::Zero(m);
    
    if (!data_ptr) {
        std::cerr << "[ControlState] Error: Failed to init due to URDF load failure." << std::endl;
        return;
    }
    
    // Initial kinematics update (Now extracting full SE3 Pose and Spatial Twist)
    MathPre::updateKinematics(model, *data_ptr, this->q_s, this->u_s, EE_FRAME_ID, params.task_dof, this->p_s, this->v_s, this->J);
    this->J_T = this->J.transpose();

    this->p_r = this->p_s;
    this->pose_start = this->p_s;
    this->pose_goal = this->p_s;
    this->traj_duration = params.traj_duration;
    this->traj_time = 0.0;
    
    // init robot proxy state
    q_x = q_s;
    u_x = u_s;
    p_x = p_s;
    p_x_prv = p_s;

    v_x = v_s;
    v_x_prv = v_s; 

    q_x_prv = q_s;
    u_x_prv = u_s;
}

// =========================================================================
// 4. Real-time Kinematics Update
// =========================================================================
void ControlState::update(const Eigen::VectorXd& measured_q, const Eigen::VectorXd& measured_dq, const Eigen::VectorXd& measured_tau, int task_dof)
{
    if (!data_ptr) return;
    
    this->q_s = unwrapJointAngles(measured_q, this->q_s);
    this->u_s = measured_dq;
    this->tau_s = measured_tau;
    
    MathPre::updateKinematics(model, *data_ptr, this->q_s, this->u_s, EE_FRAME_ID, task_dof, this->p_s, this->v_s, this->J);
    this->J_T = this->J.transpose();
}

// =========================================================================
// 5. Target Setting
// =========================================================================
void ControlState::setTargetGoal(const pinocchio::SE3& goal_pose, double duration) {
    pose_start = p_r; 
    pose_goal = goal_pose;
    traj_duration = duration;
    traj_time = 0.0;
    is_tracking = true;
}

// =========================================================================
// 6. Trajectory Interpolation (Translation: Poly5, Rotation: SLERP)
// =========================================================================
// =========================================================================
// 6. Trajectory Interpolation (Translation: Poly5, Rotation: SLERP)
// =========================================================================
void ControlState::updateTrajectory(double dt) {
    if (!is_tracking) {
        v_r.setZero();
        a_r.setZero();
        return;
    }
    
    traj_time += dt;
    if (traj_time >= traj_duration) {
        traj_time = traj_duration;
        is_tracking = false;
        p_r = pose_goal;
        v_r.setZero();
        a_r.setZero();
        return;
    }

    // Minimum Jerk Polynomial (Poly5)
    double tau = traj_time / traj_duration;
    double tau2 = tau * tau; 
    double tau3 = tau2 * tau;
    double tau4 = tau3 * tau; 
    double tau5 = tau4 * tau;
    
    double s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
    double s_dot = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / traj_duration;
    // Calculate acceleration for dynamic feedforward compensation
    double s_ddot = (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (traj_duration * traj_duration);

    // 1. Interpolate Translation
    p_r.translation() = pose_start.translation() + (pose_goal.translation() - pose_start.translation()) * s;
    
    // 2. Interpolate Rotation (log3 -> exp3)
    Eigen::Vector3d omega = MathPre::log3(pose_goal.rotation() * pose_start.rotation().transpose());
    p_r.rotation() = pinocchio::exp3(s * omega) * pose_start.rotation();
    
    // 3. Compute Reference Spatial Velocity and Acceleration
    int m = v_r.size();
    if (m >= 3) {
        // Translation
        v_r.head<3>() = (pose_goal.translation() - pose_start.translation()) * s_dot;
        a_r.head<3>() = (pose_goal.translation() - pose_start.translation()) * s_ddot;
    }
    if (m == 6) {
        // Rotation
        v_r.tail<3>() = omega * s_dot;
        a_r.tail<3>() = omega * s_ddot;
    }
}