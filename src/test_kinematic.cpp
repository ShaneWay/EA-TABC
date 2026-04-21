#include <iostream>
#include <Eigen/Dense>
#include <cmath>

// 引入 Pinocchio 解析器
#include <pinocchio/parsers/urdf.hpp>

// 引入我们需要测试的核心数学类与参数类
#include "MathPre.h"
#include "BaseParam.h"

int main() {
    std::cout << "=======================================================\n";
    std::cout << "          Test 04: MathPre Kinematics Engine           \n";
    std::cout << "=======================================================\n";

    // 1. 获取 URDF 路径 (复用 BaseParam 读取 config.yaml)
    BaseParam params;
    if (!params.loadFromYaml("../Parameters/config.yaml")) {
        std::cerr << "[Test] Warning: Using default hardcoded URDF path.\n";
        params.urdf_path = "GEN3_URDF_V12.urdf"; 
    }

    // 2. 独立初始化 Pinocchio 模型和数据缓存
    pinocchio::Model model;
    try {
        pinocchio::urdf::buildModel(params.urdf_path, model);
        std::cout << "[Test] URDF loaded successfully from: " << params.urdf_path << std::endl;
        std::cout << "[Test] Model has " << model.nq << " DoF (nq) and " << model.nv << " DoF (nv).\n";
    } catch (const std::exception& e) {
        std::cerr << "[Error] Failed to load URDF: " << e.what() << std::endl;
        return -1;
    }
    pinocchio::Data data(model);

    // 3. 获取末端执行器的 Frame ID
    // 注意：这里的名称必须与您 URDF 中定义的末端 Link 名称完全一致
    std::string ee_frame_name = "EndEffector_Link"; 
    int frame_id = 0;
    
    if (model.existFrame(ee_frame_name)) {
        frame_id = model.getFrameId(ee_frame_name);
        std::cout << "[Test] Found target frame '" << ee_frame_name << "' at ID: " << frame_id << std::endl;
    } else {
        std::cerr << "[Error] Frame '" << ee_frame_name << "' not found in the URDF!" << std::endl;
        return -1;
    }

    // 4. 准备模拟的 2D 传感器输入 (控制第1轴和第4轴)
    Eigen::Vector2d q_2d;
    q_2d << 0.0, M_PI / 4.0;  // 模拟：1轴 0度，4轴 45度
    
    Eigen::Vector2d dq_2d;
    dq_2d << 0.1, -0.2;       // 模拟：一点点关节角速度

    // 5. 准备用于接收运算结果的输出变量
    Eigen::Vector2d out_x;       // 输出位置
    Eigen::Vector2d out_x_dot;   // 输出线速度
    Eigen::Matrix2d out_J;       // 输出 2x2 降维雅可比矩阵

    std::cout << "\n[Test] Feeding data into MathPre::updateKinematics2DOF..." << std::endl;
    
    // 6. ！！！呼叫核心数学引擎 ！！！
    // 注意：内部会将第2和第3关节硬编码为 90度 (M_PI/2)
    MathPre::updateKinematics2DOF(
        model, 
        data, 
        q_2d, 
        dq_2d, 
        frame_id, 
        out_x, 
        out_x_dot, 
        out_J
    );

    // 7. 打印输出结果，验证正运动学与雅可比切片
    std::cout << "\n>>> KINEMATICS ENGINE RESULTS <<<\n";
    std::cout << "Input Joint Pos q_2d   : [" << q_2d(0) << ", " << q_2d(1) << "] rad\n";
    std::cout << "Input Joint Vel dq_2d  : [" << dq_2d(0) << ", " << dq_2d(1) << "] rad/s\n";
    std::cout << "-------------------------------------------------------\n";
    std::cout << "Output EE Position (X,Y) : [" << out_x(0) << ", " << out_x(1) << "] m\n";
    std::cout << "Output EE Velocity (Vx,Vy): [" << out_x_dot(0) << ", " << out_x_dot(1) << "] m/s\n";
    std::cout << "Output 2x2 Jacobian (J)  :\n" << out_J << "\n";
    
    // 附加测试：通过 J * dq 验证笛卡尔速度是否自洽
    Eigen::Vector2d v_from_jacobian = out_J * dq_2d;
    std::cout << "-------------------------------------------------------\n";
    std::cout << "Sanity Check (J * dq)    : [" << v_from_jacobian(0) << ", " << v_from_jacobian(1) << "] m/s\n";
    
    // 误差检查
    double err = (out_x_dot - v_from_jacobian).norm();
    std::cout << "Math Consistency Error   : " << err << " (Should be close to 0)\n";
    std::cout << "=======================================================\n";

    return 0;
}