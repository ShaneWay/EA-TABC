#include "Controller.h"
#include <iostream>
#include <iomanip>
#include <pinocchio/algorithm/rnea.hpp>

Controller::Controller(const BaseParam& param_in) 
    : params(param_in) 
{
    // Constructor uses member initialization list
}

void Controller::init(const Eigen::VectorXd& q0) {
    // 1. Initialize centralized data container (ControlState)
    state.init(params, q0);
    
    // 2. Initialize the safety supervisor (EnergyTank)
    energy_tank.init(params);

    // 3. Initialize the core control algorithm (TBAController)
    tbac.init(params, state);

    // 4. Initialize the first target pose based on the config file
    this->setTarget(params.target_x);

    this->printSystemStatus();
    
    std::cout << "[Controller] EA-TBAC Framework Fully Initialized." << std::endl;
}

void Controller::setTarget(const Eigen::VectorXd& target_x) {
    // Start from current reference pose to ensure a smooth transition
    pinocchio::SE3 new_goal = state.p_r; 
    
    if (target_x.size() >= 3) {
        new_goal.translation() = target_x.head<3>();
    }
    
    // Convert Euler angles (deg) from config to Rotation Matrix
    if (target_x.size() == 6) {
        double roll_rad  = target_x(3) * (M_PI / 180.0);
        double pitch_rad = target_x(4) * (M_PI / 180.0);
        double yaw_rad   = target_x(5) * (M_PI / 180.0);

        Eigen::AngleAxisd roll(roll_rad, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitch(pitch_rad, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd yaw(yaw_rad, Eigen::Vector3d::UnitZ());
        new_goal.rotation() = (yaw * pitch * roll).toRotationMatrix();
    }
    
    // Command the state machine to generate an interpolated trajectory
    state.setTargetGoal(new_goal, params.traj_duration);
}

Eigen::VectorXd Controller::update(const Eigen::VectorXd& measured_q, const Eigen::VectorXd& measured_dq, const Eigen::VectorXd& measured_tau) {

    // =======================================================
    // 1. KINEMATICS UPDATE
    // =======================================================
    // Update reference trajectory (p_r, v_r, a_r)
    state.updateTrajectory(params.dt);
    
    // Update actual physical state (p_s, v_s, Jacobian J)
    state.update(measured_q, measured_dq, measured_tau, params.task_dof);

    // =======================================================
    // 2. SAFETY SUPERVISION (Energy Tank)
    // =======================================================
    // Must update EnergyTank BEFORE TBAC to compute safety scaling factors
    energy_tank.update(state);

    // =======================================================
    // 3. PARAMETER MODULATION
    // =======================================================
    // Modulate stiffness and damping based on tank outputs (lambda, gamma, beta)
    BaseParam safe_params = this->params; 
    
    // Effective Stiffness: modulated by both total energy and power flow limits
    safe_params.K_T = energy_tank.gamma * energy_tank.lambda * this->params.K_T;
    
    // Effective Damping: modulated to regulate global robot power
    safe_params.B_T = energy_tank.beta * this->params.B_T;

    // Inject the modulated "safe" parameters into the core controller
    tbac.setParams(safe_params);

    // =======================================================
    // 4. CORE TBAC EXECUTION
    // =======================================================
    // Execute TBAController: compute proxy dynamics, satisfy torque bounds, 
    // and apply gravity compensation.
    Eigen::VectorXd tau_cmd = tbac.update(state);

    // =======================================================
    // 5. MONITORING & LOGGING (10 Hz Downsampling)
    // =======================================================
    static int print_counter = 0;
    static double total_run_time = 0.0;
    print_counter++;
    total_run_time += params.dt;
    
    if (print_counter >= 100) { 
        // Define a fixed-width format to prevent terminal character jitter
        Eigen::IOFormat RTFormat(3, Eigen::DontAlignCols, ", ", "", "", "", "[", "]");

        // Compute pure external wrench in Cartesian space (f_ext = (J^T)^+ * tau_ext)
        // Note: state.tau_ext has already been stripped of gravity inside TBAC
        Eigen::MatrixXd J_T_pinv = MathPre::continualizedPseudoInverse(state.J_T);
        Eigen::VectorXd f_ext = J_T_pinv * state.tau_ext;

        std::cout << "\n------------------------------------------------------------------\n"
                  << "[Monitor] Real-Time Control Loop | Time: " 
                  << std::fixed << std::setw(6) << std::setprecision(2) << total_run_time << " s\n"
                  << "------------------------------------------------------------------\n"
                  << "  p_r (Ref)       : " << state.p_r.translation().transpose().format(RTFormat) << " m\n"
                  << "  p_x (Proxy)     : " << state.p_x.translation().transpose().format(RTFormat) << " m\n"
                  << "  p_s (Actual)    : " << state.p_s.translation().transpose().format(RTFormat) << " m\n"
                  << "  tau_cmd (Motor) : " << tau_cmd.transpose().format(RTFormat) << " Nm\n"
                  << "  tau_ext (Joint) : " << state.tau_ext.transpose().format(RTFormat) << " Nm\n"
                  << "  f_ext (XYZ)     : " << f_ext.head<3>().transpose().format(RTFormat) << " N\n"
                  << "------------------------------------------------------------------"
                  << std::endl; 
                  
        print_counter = 0; 
    }
    
    return tau_cmd;
}

// =========================================================
// Print system configuration and real-time running status
// (Full parameter dump for debugging and logging)
// =========================================================
void Controller::printSystemStatus() const {
    // Define Eigen print formats for cleaner matrix and vector output
    // Matrix format: line breaks, indentation, and [] brackets
    Eigen::IOFormat MatrixFmt(4, 0, ", ", "\n", "    [", "]");
    // Vector format: single line, with [] brackets
    Eigen::IOFormat VectorFmt(4, Eigen::DontAlignCols, ", ", ", ", "", "", "[", "]");

    std::cout << "\n=================================================================\n";
    std::cout << "                 EA-TBAC SYSTEM FULL REPORT                      \n";
    std::cout << "=================================================================\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 1. Meta & Dimensions ]\n";
    std::cout << "  Config Name      : " << (params.config_name.empty() ? "None" : params.config_name) << "\n";
    std::cout << "  URDF Path        : " << params.urdf_path << "\n";
    std::cout << "  EE Frame Name    : " << params.ee_frame_name << "\n";
    std::cout << "  Control Cycle (T): " << params.T << " s\n";
    std::cout << "  Total Run Time   : " << params.run_time << " s\n";
    std::cout << "  Robot Joint DOFs : " << params.nv << "\n";
    std::cout << "  Task Space DOFs  : " << params.task_dof << "\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 2. Task-Space Proxy Parameters ]\n";
    std::cout << "  F_T (Force/Torque Limits) : " << params.F_T.format(VectorFmt) << " [N, Nm]\n";
    std::cout << "  M_T (Inertia Matrix)      :\n" << params.M_T.format(MatrixFmt) << "\n";
    std::cout << "  B_T (Damping Matrix)      :\n" << params.B_T.format(MatrixFmt) << "\n";
    std::cout << "  K_T (Stiffness Matrix)    :\n" << params.K_T.format(MatrixFmt) << "\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 3. Joint-Space Proxy Parameters ]\n";
    std::cout << "  F (Null-Space Springs Limits) : " << params.F.format(VectorFmt) << " [Nm]\n";
    std::cout << "  M (Joint Inertia Matrix)      :\n" << params.M.format(MatrixFmt) << "\n";
    std::cout << "  B (Joint Damping Matrix)      :\n" << params.B.format(MatrixFmt) << "\n";
    std::cout << "  K (Joint Stiffness Matrix)    :\n" << params.K.format(MatrixFmt) << "\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 4. SatPosCtrl (Low-Level Saturation Parameters) ]\n";
    std::cout << "  F_c (Motor Torque Limits) : " << params.F_c.format(VectorFmt) << " [Nm]\n";
    std::cout << "  K_c (Proportional Gains)  : " << params.K_c.format(VectorFmt) << "\n";
    std::cout << "  B_c (Derivative Gains)    : " << params.B_c.format(VectorFmt) << "\n";
    std::cout << "  L_c (Integral Gains)      : " << params.L_c.format(VectorFmt) << "\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 5. Energy Tank Safety Parameters ]\n";
    std::cout << "  E_total_max    : " << params.E_total_max << " J\n";
    std::cout << "  P_motion_max   : " << params.P_motion_max << " W\n";
    std::cout << "  E_tank_limits  : [" << params.E_tank_min << ", " << params.E_tank_max << "] J\n";
    std::cout << "  P_tank_min     : " << params.P_tank_min << " W\n";
    std::cout << "  E_tank_initial : " << params.E_tank_initial << " J\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 6. Initial Trajectory & Targets ]\n";
    std::cout << "  Traj Duration  : " << params.traj_duration << " s\n";
    std::cout << "  target_x (Goal) : " << params.target_x.format(VectorFmt) << " [m, deg]\n";
    std::cout << "  q_r (Ref Joint): " << params.q_r.format(VectorFmt) << " [rad]\n";
    std::cout << "  f_r (Ref Force): " << params.f_r.format(VectorFmt) << " [N, Nm]\n\n";

    // ---------------------------------------------------------
    std::cout << "[ 7. Real-Time Dynamic State ]\n";
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "  q_actual (rad) : " << state.q_s.format(VectorFmt) << "\n";
    std::cout << "  p_actual (pos) : " << state.p_s.translation().format(VectorFmt) << " [m]\n";
    std::cout << "  p_ref    (pos) : " << state.p_r.translation().format(VectorFmt) << " [m]\n";
    
    // If the task space is 6D, extract and print Euler angles for human readability
    if (params.task_dof == 6) {
        Eigen::Vector3d euler_act = state.p_s.rotation().eulerAngles(2, 1, 0); // ZYX = Yaw, Pitch, Roll
        Eigen::Vector3d euler_ref = state.p_r.rotation().eulerAngles(2, 1, 0);
        std::cout << "  p_actual (rpy) : [" << euler_act(2) << ", " << euler_act(1) << ", " << euler_act(0) << "] [rad]\n";
        std::cout << "  p_ref    (rpy) : [" << euler_ref(2) << ", " << euler_ref(1) << ", " << euler_ref(0) << "] [rad]\n";
    }

    std::cout << "  E_tank current : " << energy_tank.E_tank << " J\n";
    std::cout << "=================================================================\n\n";

    // Restore default floating-point format
    std::cout.unsetf(std::ios_base::floatfield);
}