#include "ControllerLogger.h"
#include "MathPre.hpp" 
#include <fstream>
#include <iostream>

// Include the plotting library
#include "matplotlibcpp.h" 
namespace plt = matplotlibcpp;

ControllerLogger::ControllerLogger() {}

void ControllerLogger::init(int expected_steps) {
    log_buffer.reserve(expected_steps);
    log_buffer.clear();
}

void ControllerLogger::logStep(double t, const Eigen::VectorXd& tau_cmd, const ControlState& state, const EnergyTank& tank) {
    LogData data;
    data.time = t;
    
    int num_dof = state.q_s.size();

    data.p_s = Eigen::VectorXd::Zero(6);
    data.p_x = Eigen::VectorXd::Zero(6);
    data.p_r = Eigen::VectorXd::Zero(6);

    // =========================================================
    // 1 & 2. Extract Translation and Orientation (log3)
    // =========================================================
    data.p_s.head<3>() = state.p_s.translation();
    data.p_x.head<3>() = state.p_x.translation();
    data.p_r.head<3>() = state.p_r.translation();

    data.p_s.tail<3>() = MathPre::log3(state.p_s.rotation() * state.p_r.rotation().transpose());
    data.p_x.tail<3>() = MathPre::log3(state.p_x.rotation() * state.p_r.rotation().transpose());
    data.p_r.tail<3>() = Eigen::Vector3d::Zero();

    // =========================================================
    // 3. Extract Joint Positions
    // =========================================================
    data.q_s = state.q_s;
    data.q_x = state.q_x;
    data.q_r = state.q_r;

    // =========================================================
    // 4. Compute Pure Control Torque (Remove Gravity)
    // =========================================================
    Eigen::VectorXd tau_dyn = MathPre::computeGravity(state.model, *state.data_ptr, state.q_s);
    data.tau_m = tau_cmd - tau_dyn; // Using the tau_cmd explicitly passed from main

    // =========================================================
    // 5 & 6. Cartesian and Joint External Wrench
    // =========================================================
    data.tau_ext = state.tau_ext;
    Eigen::MatrixXd J_T_pinv = MathPre::continualizedPseudoInverse(state.J_T);
    data.f_ext = J_T_pinv * state.tau_ext; 

    // =========================================================
    // 7 & 8. Extract Energy Tank Variables
    // =========================================================
    data.E_tank = tank.E_tank;
    data.T_kin = tank.T;
    data.U_pot = tank.U_total;
    data.lambda = tank.lambda;
    data.gamma = tank.gamma;
    data.beta = tank.beta;

    data.E_total_max = tank.params.E_total_max;

    data.P_task = tank.P_task;
    data.P_task_prime = tank.P_task_prime;
    data.P_motion = tank.P_motion;

    data.P_robot_nom = tank.P_robot_nom;
    data.denominator = tank.denominator;
 
    log_buffer.push_back(data);
}

bool ControllerLogger::saveToTXT(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) return false;
    if (log_buffer.empty()) return false;

    int num_dof = log_buffer[0].q_s.size();

    // Write Headers
    file << "time\t";
    for(int i=0; i<6; i++) file << "p_s_" << i << "\tp_x_" << i << "\tp_r_" << i << "\t";
    for(int i=0; i<num_dof; i++) file << "q_s_" << i << "\tq_x_" << i << "\tq_r_" << i << "\t";
    for(int i=0; i<num_dof; i++) file << "tau_m_" << i << "\ttau_ext_" << i << "\t";
    for(int i=0; i<6; i++) file << "f_ext_" << i << "\t";
    file << "E_tank\tT_kin\tU_pot\tlambda\tgamma\tbeta\t";
    file << "P_task\tP_task_prime\tP_motion\tP_robot_nom\tdenominator\n";

    // Write Data
    for (const auto& d : log_buffer) {
        file << d.time << "\t";
        for(int i=0; i<6; i++) file << d.p_s(i) << "\t" << d.p_x(i) << "\t" << d.p_r(i) << "\t";
        for(int i=0; i<num_dof; i++) file << d.q_s(i) << "\t" << d.q_x(i) << "\t" << d.q_r(i) << "\t";
        for(int i=0; i<num_dof; i++) file << d.tau_m(i) << "\t" << d.tau_ext(i) << "\t";
        for(int i=0; i<6; i++) file << d.f_ext(i) << "\t";
        file << d.E_tank << "\t" << d.T_kin << "\t" << d.U_pot << "\t" 
             << d.lambda << "\t" << d.gamma << "\t" << d.beta << "\t";
             file << d.P_task << "\t" << d.P_task_prime << "\t" << d.P_motion << d.P_robot_nom << d.denominator << "\n";
    }
    file.close();
    return true;
}

void ControllerLogger::plot() {
    if (log_buffer.empty()) return;

    int num_dof = log_buffer[0].q_s.size();
    
    std::vector<double> t;
    std::vector<std::vector<double>> p_s(6), p_x(6), p_r(6);
    std::vector<std::vector<double>> q_s(num_dof), q_x(num_dof), q_r(num_dof);
    std::vector<std::vector<double>> tau_m(num_dof), tau_ext(num_dof);
    std::vector<std::vector<double>> f_ext(6);
    
    // Energy and Scaling factors
    std::vector<double> E_tank, T_kin, U_pot;
    std::vector<double> lam, gam, bet;

    std::vector<double> E_total;
    std::vector<double> E_total_max_line;

    std::vector<double> P_task, P_task_prime, P_motion;

    std::vector<double> P_robot_nom_vec, denominator_vec;

    // Unpack data
    for (const auto& d : log_buffer) {
        t.push_back(d.time);
        for(int i=0; i<6; i++) {
            p_s[i].push_back(d.p_s(i)); p_x[i].push_back(d.p_x(i)); p_r[i].push_back(d.p_r(i));
            f_ext[i].push_back(d.f_ext(i));
        }
        for(int i=0; i<num_dof; i++) {
            q_s[i].push_back(d.q_s(i)); q_x[i].push_back(d.q_x(i)); q_r[i].push_back(d.q_r(i));
            tau_m[i].push_back(d.tau_m(i)); tau_ext[i].push_back(d.tau_ext(i));
        }
        E_tank.push_back(d.E_tank); T_kin.push_back(d.T_kin); U_pot.push_back(d.U_pot);
        lam.push_back(d.lambda); gam.push_back(d.gamma); bet.push_back(d.beta);
        E_total.push_back(d.T_kin + d.U_pot);
        E_total_max_line.push_back(d.E_total_max);

        P_task.push_back(d.P_task); 
        P_task_prime.push_back(d.P_task_prime); 
        P_motion.push_back(d.P_motion);

        P_robot_nom_vec.push_back(d.P_robot_nom);
        denominator_vec.push_back(d.denominator);
    }

    // =========================================================
    // 1-6. Base Plots (Same as before)
    // =========================================================
    plt::figure_size(1200, 900);
    std::vector<std::string> trans_labels = {"X [m]", "Y [m]", "Z [m]"};
    for(int i=0; i<3; i++) {
        plt::subplot(3, 1, i+1);
        plt::named_plot("Actual (p_s)", t, p_s[i], "k-");
        plt::named_plot("Proxy (p_x)", t, p_x[i], "b--");
        plt::named_plot("Reference (p_r)", t, p_r[i], "r:");
        plt::ylabel(trans_labels[i]);
        if(i == 0) plt::title("1. Cartesian Translation Tracking");
        plt::legend(); plt::grid(true);
    }
    plt::save("01_cartesian_translation.pdf");


    plt::figure_size(1200, 900);
    std::vector<std::string> rot_labels = {"Error X [rad]", "Error Y [rad]", "Error Z [rad]"};
    for(int i=0; i<3; i++) {
        plt::subplot(3, 1, i+1);
        plt::named_plot("Actual (p_s)", t, p_s[i+3], "k-");
        plt::named_plot("Proxy (p_x)", t, p_x[i+3], "b--");
        plt::named_plot("Reference (p_r)", t, p_r[i+3], "r:");
        plt::ylabel(rot_labels[i]);
        if(i == 0) plt::title("2. Cartesian Orientation Tracking Error"); 
        plt::legend(); plt::grid(true);
    }
    plt::save("02_cartesian_orientation.pdf");


    plt::figure_size(1200, 1200);
    for(int i=0; i<num_dof; i++) {
        plt::subplot(num_dof, 1, i+1);
        plt::named_plot("q_s", t, q_s[i], "k-");
        plt::named_plot("q_x", t, q_x[i], "b--");
        plt::named_plot("q_r", t, q_r[i], "r:");
        plt::ylabel("J" + std::to_string(i+1));
        if (i == 0) plt::title("3. Joint Space Tracking [rad]");
        if (i == 0 || i == num_dof - 1) plt::legend();
        plt::grid(true);
    }
    plt::save("03_joint_tracking.pdf");

    plt::figure_size(1200, 800);
    plt::clf();
    for(int i=0; i<num_dof; i++) plt::named_plot("tau_m " + std::to_string(i+1), t, tau_m[i]);
    plt::title("4. Pure Control Torques (Without Gravity)");
    plt::ylabel("Torque [Nm]"); plt::legend(); plt::grid(true);
    plt::save("04_command_torque.pdf");

    plt::figure_size(1200, 800);
    plt::subplot(2, 1, 1);
    plt::named_plot("F_x", t, f_ext[0]); plt::named_plot("F_y", t, f_ext[1]); plt::named_plot("F_z", t, f_ext[2]);
    plt::title("5. Cartesian External Wrench"); plt::ylabel("Force [N]"); plt::legend(); plt::grid(true);
    plt::subplot(2, 1, 2);
    plt::named_plot("M_x", t, f_ext[3]); plt::named_plot("M_y", t, f_ext[4]); plt::named_plot("M_z", t, f_ext[5]);
    plt::ylabel("Moment [Nm]"); plt::legend(); plt::grid(true);
    plt::save("05_cartesian_external_force.pdf");

    plt::figure_size(1200, 800);
    plt::clf();
    for(int i=0; i<num_dof; i++) plt::named_plot("tau_ext " + std::to_string(i+1), t, tau_ext[i]);
    plt::title("6. Joint External Torques (Without Gravity)");
    plt::ylabel("Torque [Nm]"); plt::legend(); plt::grid(true);
    plt::save("06_joint_external_torque.pdf");

    // =========================================================
    // 7. Energy States Plot
    // =========================================================
    plt::figure_size(1200, 800);
    plt::clf();
    plt::named_plot("E_tank (Stored Energy)", t, E_tank, "g-");
    plt::named_plot("E_total (T + U)", t, E_total, "r-");
    plt::named_plot("E_total_max Threshold", t, E_total_max_line, "k:");
    plt::named_plot("T (Proxy Kinetic)", t, T_kin, "b--");
    plt::named_plot("U (Proxy Potential)", t, U_pot, "m-.");
    plt::title("7. System Energy Analysis");
    plt::ylabel("Energy [J]"); plt::legend(); plt::grid(true);
    plt::save("07_system_energies.pdf");

    // =========================================================
    // 8. Safety Scaling Factors Plot
    // =========================================================
    plt::figure_size(1200, 800);
    plt::clf();
    plt::named_plot("Lambda (Stiffness Scale)", t, lam, "r-");
    plt::named_plot("Gamma (Task Power Scale)", t, gam, "b-");
    plt::named_plot("Beta (Damping Scale)", t, bet, "k--");
    plt::title("8. Energy Tank Safety Scaling Factors");
    plt::ylabel("Factor Value [0~1 or >1]"); plt::legend(); plt::grid(true);
    plt::save("08_safety_factors.pdf");

    plt::figure_size(1200, 800);
    plt::clf();
    plt::named_plot("P_task (Nominal Power)", t, P_task, "r:");        
    plt::named_plot("P_task_prime (Tank Power)", t, P_task_prime, "b--");  
    plt::named_plot("P_motion (Robot Power)", t, P_motion, "k-");      
    plt::title("9. System Power Flow Dynamics");
    plt::ylabel("Power [W]"); plt::legend(); plt::grid(true);
    plt::save("09_system_power.pdf");

    // =========================================================
    // 10. Beta Activation Analysis (阻尼触发内核分析)
    // =========================================================
    plt::figure_size(1200, 800);
    plt::clf();
    
    // 绘制理论计算功率
    plt::named_plot("P_robot_nom (Theoretical Power)", t, P_robot_nom_vec, "r-");
    
    // 绘制分母
    plt::named_plot("Denominator (-F_b * v_x)", t, denominator_vec, "b--");
    
    // 画两条极具参考价值的水平线：
    // 一条是零界线 (灰线)：分母掉到它下面，阻尼变成油门，Beta 锁死。
    // 一条是 P_motion_max (绿虚线)：假设你设了 0.1W。
    std::vector<double> zero_line(t.size(), 0.0);
    std::vector<double> limit_line(t.size(), log_buffer[0].E_total_max); // 这里借用一下，你也可以直接写死 0.1
    plt::named_plot("Zero Threshold (Beta Locked Below)", t, zero_line, "k:");

    plt::title("10. Beta Trigger Mechanics Analysis");
    plt::ylabel("Power / Value"); 
    plt::legend(); 
    plt::grid(true);
    plt::save("10_beta_analysis.pdf");
}