#ifndef BASE_PARAM_H
#define BASE_PARAM_H

#include <Eigen/Dense>
#include <string>
#include <iostream>
#include <filesystem>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <pinocchio/spatial/se3.hpp>

class BaseParam {
public:
    // ================== Meta Parameters ==================
    std::string config_name;
    std::string urdf_path; 
    std::string ee_frame_name;
    
    // ================== Time & Dimensions ==================
    double T;        // Control period (dt in paper)
    double dt;       // Alias for T (backward compatibility)
    double run_time; 
    
    int nv;          // Velocity DOFs (Number of joints)
    int num_dof;     // Alias for nv
    int task_dof;    // Task space DOFs (6 for SE3)

    // ================== Task Space Parameters (Proxy) ==================
    Eigen::MatrixXd M_T, B_T, K_T; 
    Eigen::Vector2d F_T; // Limits for translation force (N) and rotation torque (Nm)

    // ================== Joint Space Parameters (Proxy) ==================
    Eigen::MatrixXd M, B, K;       
    Eigen::VectorXd F;   // Force limits for joint-space proxy springs

    // ================== SatPosCtrl Parameters ==================
    // These define the inner-loop hardware-aware PD control
    Eigen::VectorXd K_c, B_c, L_c, F_c; 

    // ================== Reference Parameters ==================
    pinocchio::SE3 p_r;  // Current reference SE3 pose
    pinocchio::SE3 p_rA; // Experiment reference A
    pinocchio::SE3 p_rB; // Experiment reference B

    Eigen::VectorXd target_x;
    
    Eigen::VectorXd q_r;  // Joint-space reference position
    Eigen::VectorXd f_r;  // Task-space reference force (6D)
    Eigen::VectorXd f_r1; // Stage-wise force reference
    Eigen::VectorXd f_r2; 

    // ================== Energy Tank Parameters ==================
    double E_total_max;    
    double P_motion_max;   
    double E_tank_max;     
    double E_tank_min;     
    double P_tank_min;     
    double E_tank_initial; 

    double traj_duration;

    // =========================================================
    // Constructor: Sane defaults for a typical 7-DOF arm
    // =========================================================
    BaseParam() : 
        T(0.001), dt(0.001), run_time(10.0), nv(7), num_dof(7), task_dof(6),
        E_total_max(1.5), P_motion_max(0.3), E_tank_max(5.5),      
        E_tank_min(0.5), P_tank_min(-0.5), E_tank_initial(5.0),  
        traj_duration(3.0), ee_frame_name("EndEffector_Link")
    {
        p_r.setIdentity(); p_rA.setIdentity(); p_rB.setIdentity();
        resizeAndInitMatrices();
    }

    // Allocate memory and set basic identities
    void resizeAndInitMatrices() {
        M_T = Eigen::MatrixXd::Identity(task_dof, task_dof);
        B_T = Eigen::MatrixXd::Identity(task_dof, task_dof);
        K_T = Eigen::MatrixXd::Identity(task_dof, task_dof);
        F_T << 100.0, 10.0;

        target_x = Eigen::VectorXd::Zero(task_dof);

        q_r = Eigen::VectorXd::Zero(nv);
        f_r = Eigen::VectorXd::Zero(task_dof);
        f_r1 = Eigen::VectorXd::Zero(task_dof);
        f_r2 = Eigen::VectorXd::Zero(task_dof);

        M = Eigen::MatrixXd::Identity(nv, nv); 
        B = Eigen::MatrixXd::Identity(nv, nv); 
        K = Eigen::MatrixXd::Identity(nv, nv); 
        F = Eigen::VectorXd::Constant(nv, 30.0);

        K_c = Eigen::VectorXd::Constant(nv, 1000.0);
        B_c = Eigen::VectorXd::Constant(nv, 20.0);
        L_c = Eigen::VectorXd::Constant(nv, 200.0);
        F_c = Eigen::VectorXd::Constant(nv, 40.0); 
    }

    // Core YAML loading function with strict existence checks
    bool loadFromYaml(const std::string& filepath) {
        try {
            YAML::Node config = YAML::LoadFile(filepath);
            std::cout << "[BaseParam] Loading file: " << filepath << std::endl;

            // 1. Resolve Dimensions First (Critical for memory allocation)
            bool dim_changed = false;
            if (config["nv"]) { nv = config["nv"].as<int>(); num_dof = nv; dim_changed = true; }
            else if (config["num_dof"]) { nv = config["num_dof"].as<int>(); num_dof = nv; dim_changed = true; }
            
            if (config["task_dof"]) { task_dof = config["task_dof"].as<int>(); dim_changed = true; }
            
            if (dim_changed) resizeAndInitMatrices();

            // 2. Helper Lambdas for safe key reading
            auto readDouble = [&](const std::string& key, double& val) { 
                if (config[key]) val = config[key].as<double>(); 
            };
            auto readString = [&](const std::string& key, std::string& val) { 
                if (config[key]) val = config[key].as<std::string>(); 
            };
            auto readVector = [&](const std::string& key, Eigen::VectorXd& vec, int expected_size) {
                if (config[key]) {
                    std::vector<double> raw = config[key].as<std::vector<double>>();
                    if (raw.size() == (size_t)expected_size) {
                        for (int i = 0; i < expected_size; ++i) vec(i) = raw[i];
                    } else {
                        std::cerr << "[WARNING] " << key << " size mismatch. Expected " << expected_size << std::endl;
                    }
                }
            };
            // Smart Matrix Reader: Handles both full matrix and diagonal vector
            auto readSmartMatrix = [&](const std::string& key, Eigen::MatrixXd& mat, int rows, int cols) {
                if (config[key]) {
                    std::vector<double> raw = config[key].as<std::vector<double>>();
                    if (raw.size() == (size_t)(rows * cols)) { // Full matrix
                        for (int i = 0; i < rows; ++i)
                            for (int j = 0; j < cols; ++j) mat(i, j) = raw[i * cols + j];
                    } else if (rows == cols && raw.size() == (size_t)rows) { // Diagonal vector
                        mat.setZero();
                        for (int i = 0; i < rows; ++i) mat(i, i) = raw[i];
                    }
                }
            };

            // 3. Start Reading
            if (config["dt"]) { T = config["dt"].as<double>(); dt = T; }
            else if (config["T"]) { T = config["T"].as<double>(); dt = T; }

            readDouble("run_time", run_time);
            readDouble("traj_duration", traj_duration);
            readString("urdf_path", urdf_path);
            readString("ee_frame_name", ee_frame_name);

            // Task Space
            readSmartMatrix("M_T", M_T, task_dof, task_dof);
            readSmartMatrix("B_T", B_T, task_dof, task_dof);
            readSmartMatrix("K_T", K_T, task_dof, task_dof);
            if (config["F_T"]) {
                std::vector<double> ft = config["F_T"].as<std::vector<double>>();
                if (ft.size() == 2) F_T << ft[0], ft[1];
            }

            // Joint Space Proxy
            readSmartMatrix("M", M, nv, nv);
            readSmartMatrix("B", B, nv, nv);
            readSmartMatrix("K", K, nv, nv);
            readVector("F", F, nv);

            // SatPosCtrl (Hardware Interface)
            readVector("K_c", K_c, nv);
            readVector("B_c", B_c, nv);
            readVector("L_c", L_c, nv);
            readVector("F_c", F_c, nv);

            // References
            readVector("q_r", q_r, nv);
            readVector("target_x", target_x, task_dof);
            readVector("f_r", f_r, task_dof);
            readVector("f_r1", f_r1, task_dof);
            readVector("f_r2", f_r2, task_dof);

            // Energy Tank Group
            if (config["energy_tank"]) {
                YAML::Node et = config["energy_tank"];
                if (et["E_total_max"]) E_total_max = et["E_total_max"].as<double>();
                if (et["P_motion_max"]) P_motion_max = et["P_motion_max"].as<double>();
                if (et["E_tank_max"]) E_tank_max = et["E_tank_max"].as<double>();
                if (et["E_tank_min"]) E_tank_min = et["E_tank_min"].as<double>();
                if (et["P_tank_min"]) P_tank_min = et["P_tank_min"].as<double>();
                if (et["E_tank_initial"]) E_tank_initial = et["E_tank_initial"].as<double>();
            }

            return true;
        } catch (const std::exception& e) {
            std::cerr << "[ERROR] YAML Parsing: " << e.what() << std::endl;
            return false;
        }
    }
};

#endif