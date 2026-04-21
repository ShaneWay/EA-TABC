#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "BaseParam.h"
#include "ControlState.h"
#include "EnergyTank.h"
#include "TBAController.h"
#include <Eigen/Dense>
#include <string>

/**
 * @brief Top-level Controller class that orchestrates the EA-TBAC framework.
 * It manages state updates, energy safety reviews, and the core TBAC algorithm.
 */
class Controller {
public:
    /**
     * @brief Constructor for the Controller.
     * @param param_in The base configuration loaded from YAML.
     */
    explicit Controller(const BaseParam& param_in);

    /**
     * @brief Initializes all sub-modules (State, Tank, TBAC) based on initial joint configuration.
     * @param q0 Initial joint angles measured from the robot.
     */
    void init(const Eigen::VectorXd& q_init);

    /**
     * @brief Main control loop. 
     * Orchestrates data flow: Sensors -> Kinematics -> EnergyTank -> Parameters Modulation -> TBAC.
     * @param measured_q Current joint positions.
     * @param measured_dq Current joint velocities.
     * @return Eigen::VectorXd Final command torque for the actuators.
     */
    Eigen::VectorXd update(const Eigen::VectorXd& measured_q, const Eigen::VectorXd& measured_dq, const Eigen::VectorXd& measured_tau);

    /**
     * @brief Sets a new target goal in Cartesian space for the end-effector.
     * @param target_x A 6D vector [x, y, z, roll, pitch, yaw].
     */
    void setTarget(const Eigen::VectorXd& target_x);

    /**
     * @brief Prints the current system status to the console for monitoring.
     */
    void printSystemStatus() const;

    // Getters for external access (e.g., logging or GUI)
    const EnergyTank& getEnergyTank() const { return energy_tank; }
    const BaseParam& getParams() const { return params; }
    const ControlState& getState() const { return state; }

private:
    BaseParam params;           // Static hardware and gain parameters
    EnergyTank energy_tank;     // Passive safety supervisor
    ControlState state;         // Centralized kinematic and dynamic state
    TBAController tbac;         // Core execution engine (Torque-Bounded Admittance)
};

#endif // CONTROLLER_H