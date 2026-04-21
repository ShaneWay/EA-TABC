#ifndef TBA_CONTROLLER_H
#define TBA_CONTROLLER_H

#include <Eigen/Dense>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <string> 
#include "MathPre.hpp" 
#include "ControlState.h"
#include "BaseParam.h"

class TBAController {
public:
    // Constructor: Initializes the model and parameters
    TBAController();

    // Initialize the control state
    void init(const BaseParam& params, ControlState& state);

    // Main controller loop (Corresponds to paper Eq. 18a - 18g)
    Eigen::VectorXd update(ControlState& state);

    void setParams(const BaseParam& params) { params_ = params; }

private:
    BaseParam params_;
    // Internal intermediate variables
    Eigen::VectorXd q_x_star; // Unconstrained proxy joint position (Eq. 36n)
    Eigen::VectorXd u_x_star; // Unconstrained proxy joint velocity (Eq. 36m)
    
    // ================== Controller Internal States ==================
    Eigen::VectorXd b_xs_prv; 

    // ================== Core Algorithm Functions ==================
    // Paper Eq. 36: Compute the combined dynamics of the dual-proxy system in task and joint spaces
    void computeTwoProxies(ControlState& state);
    
    // Paper Eq. 16: Torque saturation and proxy position correction
    Eigen::VectorXd computeSatPosCtrl(ControlState& state);
};

#endif // TBA_CONTROLLER_H