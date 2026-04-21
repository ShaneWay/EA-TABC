#include <iostream>
#include <string>
#include <vector>
#include <math.h>
#include <chrono>
#include <thread>
#include <future>

#include <KDetailedException.h>
#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <ActuatorConfigClientRpc.h>
#include <SessionClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientUdp.h>
#include <TransportClientTcp.h>
#include "utilities.h"

// Includes for the Admittance Controller
#include <Eigen/Dense>

#include "ControlState.h"
#include "Controller.h"
#include "BaseParam.h"
#include "ControllerLogger.h"

namespace k_api = Kinova::Api;

#define PORT 10000
#define PORT_REAL_TIME 10001
constexpr auto TIMEOUT_DURATION = std::chrono::seconds{20};
constexpr auto TIMEOUT_PROMISE_DURATION = std::chrono::seconds{20};

// Get system time in microseconds
int64_t GetTickUs() {
    struct timespec start;
    clock_gettime(CLOCK_MONOTONIC, &start);
    return (start.tv_sec * 1000000LLU) + (start.tv_nsec / 1000);
}

// Action completion callback listener
std::function<void(k_api::Base::ActionNotification)> 
create_event_listener_by_promise(std::promise<k_api::Base::ActionEvent>& finish_promise) {
    return [&finish_promise] (k_api::Base::ActionNotification notification) {
        const auto action_event = notification.action_event();
        if (action_event == k_api::Base::ActionEvent::ACTION_END || 
            action_event == k_api::Base::ActionEvent::ACTION_ABORT) {
            finish_promise.set_value(action_event);
        }
    };
}

bool example_angular_action_movement(k_api::Base::BaseClient* base) 
{
    std::cout << "Moving to predefined starting posture..." << std::endl;

    auto action = k_api::Base::Action();
    action.set_name("Example angular action movement");
    action.set_application_data("");

    auto reach_joint_angles = action.mutable_reach_joint_angles();
    auto joint_angles = reach_joint_angles->mutable_joint_angles();

    auto actuator_count = base->GetActuatorCount();

    // Default starting posture: Arm straight up with slight bends
    // You can modify this array to set your preferred starting pose for the impedance test
    float exp_start_angle[] = {0.073, 28.099, 179.942, 281.407, 359.992, 286.364, 180.197};
    
    for (size_t i = 0; i < actuator_count.count(); ++i) 
    {
        auto joint_angle = joint_angles->add_joint_angles();
        joint_angle->set_joint_identifier(i);
        joint_angle->set_value(exp_start_angle[i]);
    }

    std::promise<k_api::Base::ActionEvent> finish_promise;
    auto finish_future = finish_promise.get_future();
    auto promise_notification_handle = base->OnNotificationActionTopic(
        create_event_listener_by_promise(finish_promise),
        k_api::Common::NotificationOptions()
    );

    base->ExecuteAction(action);
    const auto status = finish_future.wait_for(TIMEOUT_DURATION);
    base->Unsubscribe(promise_notification_handle);

    if(status != std::future_status::ready)
    {
        std::cout << "Timeout on action notification wait" << std::endl;
        return false;
    }
    const auto promise_event = finish_future.get();
    std::cout << "Starting posture reached. Event: " << k_api::Base::ActionEvent_Name(promise_event) << std::endl; 
    return true;
}

// Core control logic: Multi-Task Energy-Aware Impedance Control
bool example_admittance_control(k_api::Base::BaseClient* base, 
                                k_api::BaseCyclic::BaseCyclicClient* base_cyclic, 
                                k_api::ActuatorConfig::ActuatorConfigClient* actuator_config) {
    bool return_status = true;
    unsigned int actuator_count = base->GetActuatorCount().count();

    // ==========================================================
    // 1. Initialize Parameters and the Controller
    // ==========================================================
    BaseParam params;
    std::string yaml_path = "../Parameters/config.yaml"; // Ensure path is correct relative to execution directory
    if (!params.loadFromYaml(yaml_path)) {
        std::cerr << "[ERROR] Could not load YAML configuration." << std::endl;
        return false;
    }

    // Validate that the hardware matches the YAML config
    if (actuator_count != (unsigned int)params.num_dof) {
        std::cerr << "[ERROR] Hardware actuator count (" << actuator_count 
                  << ") does not match YAML num_dof (" << params.num_dof << ")." << std::endl;
        return false;
    }

    // Instantiate our advanced SE(3) controller
    Controller controller(params);

    // ==========================================================
    // 2. Clear Faults and Prepare Hardware
    // ==========================================================
    try {
        base->ClearFaults();
    } catch(...) {
        std::cout << "Unable to clear robot faults." << std::endl;
        return false;
    }

    k_api::BaseCyclic::Feedback base_feedback;
    k_api::BaseCyclic::Command  base_command;
    auto servoing_mode = k_api::Base::ServoingModeInformation();

    std::cout << "\nInitializing 6-DOF Cartesian Impedance Controller..." << std::endl;
    try {
        // Switch to low-level 1ms servoing mode
        servoing_mode.set_servoing_mode(k_api::Base::ServoingMode::LOW_LEVEL_SERVOING);
        base->SetServoingMode(servoing_mode);
        
        // Fetch current feedback to initialize state variables safely
        base_feedback = base_cyclic->RefreshFeedback();
        
        // N-DOF dynamic initialization
        Eigen::VectorXd q_init = Eigen::VectorXd::Zero(actuator_count);
       
        for (unsigned int i = 0; i < actuator_count; i++) {
            // Send current position back to prevent following errors
            base_command.add_actuators()->set_position(base_feedback.actuators(i).position());
            
            // Extract initial position in radians
            q_init[i] = base_feedback.actuators(i).position() * (M_PI / 180.0);
        }
        
        // Fully encapsulated state initialization via the controller
        controller.init(q_init);
        base_feedback = base_cyclic->Refresh(base_command);

        std::cout << "\n=======================================================" << std::endl;
        std::cout << " [WARNING] 6-DOF SE(3) IMPEDANCE CONTROL ACTIVE!" << std::endl;
        std::cout << " [WARNING] BE READY TO INTERVENE IF INSTABILITY OCCURS!" << std::endl;
        std::cout << "=======================================================\n" << std::endl;

        std::cout << "=======================================================\n" << std::endl;
        std::cout << " Please enter a [SPACE] and press [ENTER] to continue (any other input will cancel): ";
        std::string user_input;
        std::getline(std::cin, user_input);
        if (user_input != " ") {
            std::cout << "Space not detected, operation cancelled. Exiting safely." << std::endl;
            return false; // Safely exit the current function
        }
        std::cout << "Confirmation successful, continuing execution..." << std::endl;
        std::cout << "=======================================================\n" << std::endl;

        ControllerLogger logger;
        int total_expected_steps = static_cast<int>(params.run_time * 1000);
        logger.init(total_expected_steps);

        // Switch ALL joints to TORQUE mode
        auto control_mode_message = k_api::ActuatorConfig::ControlModeInformation();
        control_mode_message.set_control_mode(k_api::ActuatorConfig::ControlMode::TORQUE);
        
        for (unsigned int i = 0; i < actuator_count; i++) {
            actuator_config->SetControlMode(control_mode_message, i + 1);
        }
        
        int timer_count = 0;
        int64_t now = 0;
        int64_t last = GetTickUs();

        // ==========================================================
        // 3. Real-Time Control Loop (1 kHz)
        // ==========================================================
        std::vector<int64_t> loop_exec_times;
        loop_exec_times.reserve(total_expected_steps);

        Eigen::VectorXd q_meas = Eigen::VectorXd::Zero(actuator_count);
        Eigen::VectorXd dq_meas = Eigen::VectorXd::Zero(actuator_count);
        Eigen::VectorXd tau_meas = Eigen::VectorXd::Zero(actuator_count);

        while (timer_count < total_expected_steps) {
            now = GetTickUs();

            if (now - last >= 1000) {
                int64_t t_start = GetTickUs();
                
                // A. Read Sensor Feedback 
                // Hardware provides deg and deg/s -> convert strictly to rad and rad/s
                for (unsigned int i = 0; i < actuator_count; i++) {
                    q_meas[i] = base_feedback.actuators(i).position() * (M_PI / 180.0);
                    dq_meas[i] = base_feedback.actuators(i).velocity() * (M_PI / 180.0); // Crucial for correct Twist calculation
                    tau_meas[i] = base_feedback.actuators(i).torque();

                    // Maintain position command buffer (hardware requirement for Kortex)
                    base_command.mutable_actuators(i)->set_position(base_feedback.actuators(i).position());
                }

                // B. Execute Controller Core Update
                // Encapsulates SE(3) Kinematics, Energy Tank passivity review, and Torque Generation
                Eigen::VectorXd tau_cmd = controller.update(q_meas, dq_meas, tau_meas);

                // C. Log current frame data (Translations and Euler angles will be automatically extracted)
                double time_sec = timer_count / 1000.0;
                logger.logStep(time_sec, tau_cmd, controller.getState(), controller.getEnergyTank());
                
                // D. Construct hardware torque command
                base_command.set_frame_id(base_command.frame_id() + 1);
                if (base_command.frame_id() > 65535) base_command.set_frame_id(0);

                for (unsigned int i = 0; i < actuator_count; i++) {
                    base_command.mutable_actuators(i)->set_torque_joint(tau_cmd[i]);
                    base_command.mutable_actuators(i)->set_command_id(base_command.frame_id());
                }

                // E. Send command and refresh sensor feedback
                try {
                    base_feedback = base_cyclic->Refresh(base_command, 0);
                } catch (k_api::KDetailedException& ex) {
                    std::cout << "[ERROR] Kortex exception: " << ex.what() << std::endl;
                    break; // Break the loop safely if communication fails
                }

                int64_t t_end = GetTickUs();
                loop_exec_times.push_back(t_end - t_start);

                timer_count++;
                
                // Advance the precise clock by 1ms to prevent long-term drift
                last += 1000; 
            }
        }

        std::cout << "\nImpedance Control Test Completed." << std::endl;

        // Restore actuators to POSITION mode safely
        control_mode_message.set_control_mode(k_api::ActuatorConfig::ControlMode::POSITION);
        for (unsigned int i = 0; i < actuator_count; i++) {
            actuator_config->SetControlMode(control_mode_message, i + 1);
        }
        std::cout << "Actuators safely restored to POSITION mode." << std::endl;

        // ==========================================================
        // 4. Performance Statistics & Plotting
        // ==========================================================
        if (!loop_exec_times.empty()) {
            int64_t max_time = 0;
            int64_t min_time = 9999999;
            int64_t sum_time = 0;
            int violations = 0;

            for (auto t : loop_exec_times) {
                if (t > max_time) max_time = t;
                if (t < min_time) min_time = t;
                sum_time += t;
                if (t > 1000) violations++; // Count executions taking more than 1ms
            }

            std::cout << "\n--- Real-Time Performance Statistics ---" << std::endl;
            std::cout << " Total Frames Executed: " << loop_exec_times.size() << std::endl;
            std::cout << " Average Execution Time: " << (double)sum_time / loop_exec_times.size() << " us" << std::endl;
            std::cout << " Minimum Execution Time: " << min_time << " us" << std::endl;
            std::cout << " Maximum Execution Time: " << max_time << " us" << std::endl;
            std::cout << " Deadline Violations (>1000us): " << violations << " (" 
                      << ((double)violations / loop_exec_times.size() * 100.0) << "%)" << std::endl;
            std::cout << "----------------------------------------\n" << std::endl;
        }

        logger.saveToTXT("control_log.txt");
        logger.plot();

    } catch (k_api::KDetailedException& ex) {
        std::cout << "API error: " << ex.what() << std::endl;
        return_status = false;
    } catch (std::runtime_error& ex2) {
        std::cout << "Error: " << ex2.what() << std::endl;
        return_status = false;
    }
    
    // Restore Servoing Mode to Single Level
    servoing_mode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    base->SetServoingMode(servoing_mode);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    return return_status;
}

int main(int argc, char **argv) {
    auto parsed_args = ParseExampleArguments(argc, argv);
    auto error_callback = [](k_api::KError err){ std::cout << "_________ callback error _________" << err.toString(); };
    
    std::cout << "Creating transport objects..." << std::endl;
    auto transport = new k_api::TransportClientTcp();
    auto router = new k_api::RouterClient(transport, error_callback);
    transport->connect(parsed_args.ip_address, PORT);

    auto transport_real_time = new k_api::TransportClientUdp();
    auto router_real_time = new k_api::RouterClient(transport_real_time, error_callback);
    transport_real_time->connect(parsed_args.ip_address, PORT_REAL_TIME);

    auto create_session_info = k_api::Session::CreateSessionInfo();
    create_session_info.set_username("admin");
    create_session_info.set_password("admin");
    create_session_info.set_session_inactivity_timeout(60000);   
    create_session_info.set_connection_inactivity_timeout(2000); 

    auto session_manager = new k_api::SessionManager(router);
    session_manager->CreateSession(create_session_info);
    auto session_manager_real_time = new k_api::SessionManager(router_real_time);
    session_manager_real_time->CreateSession(create_session_info);

    auto base = new k_api::Base::BaseClient(router);
    auto base_cyclic = new k_api::BaseCyclic::BaseCyclicClient(router_real_time);
    auto actuator_config = new k_api::ActuatorConfig::ActuatorConfigClient(router);

    bool success = true;
    
    // Move to starting configuration before starting admittance control
    success &= example_angular_action_movement(base);
    
    // Launch the Real-Time Impedance/Admittance Control loop
    success &= example_admittance_control(base, base_cyclic, actuator_config);

    if (!success) {
        std::cout << "There has been an unexpected error." << std::endl;
    }

    session_manager->CloseSession();
    session_manager_real_time->CloseSession();

    router->SetActivationStatus(false);
    transport->disconnect();
    router_real_time->SetActivationStatus(false);
    transport_real_time->disconnect();

    delete base; delete base_cyclic; delete actuator_config;
    delete session_manager; delete session_manager_real_time;
    delete router; delete router_real_time;
    delete transport; delete transport_real_time;

    return success ? 0 : 1;
}