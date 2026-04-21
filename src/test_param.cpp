#include <iostream>
#include <cmath>
#include <Eigen/Dense>

#include "BaseParam.h"
#include "Controller.h"

int main() {
    std::cout << "=======================================================\n";
    std::cout << "       Test 03: Parameter Loading & Status Print       \n";
    std::cout << "=======================================================\n";

    // 1. 实例化参数类并读取 YAML
    BaseParam params;
    
    // 注意：请确保路径正确，如果 yaml 在上一级目录，可以改为 "../config.yaml"
    std::string config_path = "../Parameters/config.yaml"; 
    
    std::cout << "[Test] Attempting to load config from: " << config_path << std::endl;
    if (!params.loadFromYaml(config_path)) {
        std::cerr << "[Test] Warning: Failed to load YAML, proceeding with safe default parameters.\n";
        // 如果没有找到 YAML，给个默认 URDF 防止 Pinocchio 崩溃
        params.urdf_path = "GEN3_URDF_V12.urdf"; 
    } else {
        std::cout << "[Test] YAML loaded successfully.\n";
    }

    // 2. 实例化控制器
    Controller controller(params);

    // 3. 模拟机械臂初始状态 (例如：1轴 0度，4轴 45度)
    Eigen::Vector2d q_init;
    q_init << 0.0, M_PI / 4.0; 

    std::cout << "\n[Test] Initializing controller with mock joint angles..." << std::endl;
    controller.init(q_init);

    // 4. 打印【初始化后】的系统状态
    std::cout << "\n>>> PRINTING STATUS AFTER INIT <<<" << std::endl;
    controller.printSystemStatus();

    // 5. 模拟一个控制周期的运行
    std::cout << "[Test] Simulating one control step (dt = " << params.dt << "s)..." << std::endl;
    
    // 假设机械臂稍微动了一点点，并产生了一点速度
    Eigen::Vector2d q_meas;
    q_meas << 0.001, (M_PI / 4.0) + 0.002; 
    
    Eigen::Vector2d dq_meas;
    dq_meas << 0.05, 0.1; // 假装有速度

    // 执行核心计算
    Eigen::Vector2d tau_cmd = controller.update(q_meas, dq_meas);
    std::cout << "[Test] Output Torque Command: [" << tau_cmd(0) << ", " << tau_cmd(1) << "] N.m\n";

    // 6. 打印【更新后】的系统状态
    std::cout << "\n>>> PRINTING STATUS AFTER UPDATE <<<" << std::endl;
    controller.printSystemStatus();

    std::cout << "\n[Test] Finished successfully!\n";
    return 0;
}