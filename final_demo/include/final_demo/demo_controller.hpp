#ifndef ROBO720_2026_final_demo__DEMO_CONTROLLER_HPP_
#define ROBO720_2026_final_demo__DEMO_CONTROLLER_HPP_

#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <urdf/model.h>

#include <Eigen/Dense>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntspaceinertiamatrix.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace final_demo {

class DemoController : public controller_interface::ControllerInterface {
    public:
        // Controller interface
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;
        controller_interface::return_type update(
            const rclcpp::Time& time, const rclcpp::Duration& period) override;
        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    private:

        // Non-RT (realtime) subscriber
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_subscriber_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr marker_pose_subscriber_;

        // Non-RT end-effector pose publisher
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr marker_pose_pub_;
        
        // Buffer for RT update() loop (store a shared_ptr instead of the message itself -> less copying)
        realtime_tools::RealtimeBuffer<std::shared_ptr<KDL::Frame>> rt_goal_pose_buffer_;
        realtime_tools::RealtimeBuffer<std::shared_ptr<KDL::Frame>> rt_marker_pose_buffer_;

         // Flags
        std::atomic<bool> pose_detected_ {false}; // updated for each received marker_pose message, false if no detection
        std::atomic<bool> marker_found_{false}; // true when the marker is found for the first time

        std::string robot_description_;
        std::vector<std::string> command_interface_types_;
        std::vector<std::string> state_interface_types_;

        Vector7d position_interface_vals_;
        Vector7d velocity_interface_vals_;

        std::vector<std::string> joint_names_;
        std::string root_link_;
        std::string tip_link_;
        std::string optical_link_;

        KDL::Tree tree_;
        KDL::Chain chain_;
        KDL::Chain chain_optical_;
        std::unique_ptr<Solver> solver_;
        std::unique_ptr<Solver> solver_optical_;

        // KDL variables
        KDL::JntSpaceInertiaMatrix M_kdl_;
        KDL::JntArray G_kdl_;
        KDL::JntArray C_kdl_;
        KDL::Jacobian J_kdl_;
        KDL::JntArray q_kdl_;
        KDL::JntArray q_dot_kdl_;
        KDL::Frame x_kdl_;
        KDL::Frame xd_kdl_;
        KDL::Twist xe_kdl_;
        KDL::Frame T_cam_marker_;
        KDL::Frame T_base_cam_;
        KDL::Frame T_marker_goal_;
        KDL::Frame marker_pose_base_;

        // Eigen variables
        Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS> M_;
        Vector7d G_;
        Vector7d C_;
        Eigen::Matrix<double, NUM_TASK, NUM_JOINTS> J_;
        Eigen::Matrix<double, NUM_JOINTS, NUM_TASK> J_pinv_;
        std::vector<double> p_gains_;
        std::vector<double> d_gains_;
        Vector6d Kp_;
        Vector7d Kd_;
        Vector7d q_;
        Vector7d q_dot_;
        Vector7d q_dot_cmd_; // command velocity
        Vector7d e_dot_;
        Vector6d xe_;
        Vector6d xd_dot_;
        Vector7d u_;
        Vector7d tau_; 

        double elapsed_time_{0.0};

        // Subscriber callbacks
        void goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg);
        void marker_pose_callback(const std::shared_ptr<std_msgs::msg::Float64MultiArray> msg);

        // Method for publishing current end-effector pose
        void publish_current_pose(const rclcpp::Time& stamp);
        void publish_marker_pose(const rclcpp::Time& stamp);

        // Read joint states from the hardware state interface
        void updateJointStates();

        // Debug print functions to reduce clutter in the controller code
        void kdl_chain_error_print(const std::string& tip_link);
        void kdl_chain_success_print(const std::string& tip_link, const KDL::Chain& chain);

};

}  // namespace final_demo

#endif  // ROBO720_2026_final_demo__DEMO_CONTROLLER_HPP_