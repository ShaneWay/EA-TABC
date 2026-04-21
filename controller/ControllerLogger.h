#ifndef CONTROLLER_LOGGER_H
#define CONTROLLER_LOGGER_H

#include <vector>
#include <string>
#include <Eigen/Dense>

#include "ControlState.h"
#include "EnergyTank.h" // 必须包含 EnergyTank

/**
 * @brief Structure to store a single frame of control data specifically 
 * formatted to generate the 8 requested analytical plots.
 */
struct LogData {
    double time;
    
    // 1 & 2. Cartesian Poses (6D: Translation + log3 Rotation Vector)
    Eigen::VectorXd p_s;     // Actual task pose
    Eigen::VectorXd p_x;     // Proxy task pose
    Eigen::VectorXd p_r;     // Reference task pose
    
    // 3. Joint Positions
    Eigen::VectorXd q_s;     
    Eigen::VectorXd q_x;     
    Eigen::VectorXd q_r;     
    
    // 4. Command Torque (Without Gravity)
    Eigen::VectorXd tau_m;   
    
    // 5. Cartesian External Force & 6. Joint External Torque
    Eigen::VectorXd f_ext;   
    Eigen::VectorXd tau_ext; 

    // 7 & 8. Energy Tank Safety States
    double E_total_max;

    double E_tank;
    double T_kin;            // Proxy kinetic energy
    double U_pot;            // Proxy potential energy
    double lambda;           // Stiffness scaling factor
    double gamma;            // Task power scaling factor
    double beta;             // Damping scaling factor

    double P_task;           // Nominal task power
    double P_task_prime;     // Regulated power flow of the tank
    double P_motion;         // Actual robot motion power

    double P_robot_nom;
    double denominator;
};

class ControllerLogger {
public:
    ControllerLogger();

    /**
     * @brief Initialize memory and reserve buffer size.
     */
    void init(int expected_steps);

    /**
     * @brief Log a single control step. Includes EnergyTank data tracking.
     */
    void logStep(double t, const Eigen::VectorXd& tau_cmd, const ControlState& state, const EnergyTank& tank);

    /**
     * @brief Save the current log buffer to a tab-separated TXT file.
     */
    bool saveToTXT(const std::string& filename);

    /**
     * @brief Generate 8 analytical plots using matplotlibcpp.
     */
    void plot();

private:
    std::vector<LogData> log_buffer;
};

#endif // CONTROLLER_LOGGER_H