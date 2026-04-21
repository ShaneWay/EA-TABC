#ifndef CONTROL_STATE_H
#define CONTROL_STATE_H

#include <Eigen/Dense>
#include <string>
#include <memory>
#include "BaseParam.h"

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/spatial/se3.hpp>

class ControlState {
public:
    // ================== Real-time Kinematic State (SE3) ==================
    pinocchio::SE3 p_s;       // Actual SE3 pose
    Eigen::VectorXd v_s;
    
    Eigen::VectorXd q_s;       
    Eigen::VectorXd u_s; 

    Eigen::VectorXd tau_s;
    Eigen::VectorXd tau;

    Eigen::VectorXd tau_ext;
    
    Eigen::MatrixXd J;       
    Eigen::MatrixXd J_T;
    // ================== Joint-Space Proxy States ==================
    Eigen::VectorXd q_x;     
    Eigen::VectorXd q_x_prv; 
    Eigen::VectorXd u_x;     
    Eigen::VectorXd u_x_prv; 

    // ================== Task-Space Proxy States ==================
    pinocchio::SE3 p_x;      
    pinocchio::SE3 p_x_prv;  
    Eigen::VectorXd v_x;     
    Eigen::VectorXd v_x_prv; 

    // ================== Trajectory Generator (SE3) ==================
    pinocchio::SE3 pose_start; 
    pinocchio::SE3 pose_goal;  
    double traj_duration;    
    double traj_time;        
    bool is_tracking;
    
    // ================== Reference Inputs ==================
    pinocchio::SE3 p_r;       
    Eigen::VectorXd v_r; 
    Eigen::VectorXd a_r; 
    Eigen::VectorXd q_r;      
    Eigen::VectorXd u_r;      
    Eigen::VectorXd aq_r;     
    Eigen::VectorXd f_r; 
    Eigen::VectorXd f_r1; 
    Eigen::VectorXd f_r2; 

    Eigen::VectorXd f_s; // Task-space measured force/torque (6D)

    // ================== Pinocchio Internal ==================
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data_ptr; 
    pinocchio::FrameIndex EE_FRAME_ID;

    ControlState();
    bool loadUrdf(const std::string& urdf_path, const std::string& frame_name);
    void init(const BaseParam& params, const Eigen::VectorXd& initial_q);
    void update(const Eigen::VectorXd& measured_q, const Eigen::VectorXd& measured_dq, const Eigen::VectorXd& measured_tau, int task_dof);

    void setTargetGoal(const pinocchio::SE3& goal_pose, double duration);
    void updateTrajectory(double dt);

private:
    Eigen::VectorXd unwrapJointAngles(const Eigen::VectorXd& q_raw, const Eigen::VectorXd& q_prev);
};

#endif // CONTROL_STATE_H