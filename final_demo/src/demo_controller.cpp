#include "final_demo/demo_controller.hpp"
#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <urdf/model.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <kdl/frames.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>


namespace final_demo {


controller_interface::return_type DemoController::update(
  const rclcpp::Time& time,
  const rclcpp::Duration& period) {
    // Update joint states from hardware state interface
    updateJointStates();

    elapsed_time_ = elapsed_time_ + period.seconds();

    // Save current state to KDL variables for solvers
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
        q_dot_kdl_(i) = velocity_interface_vals_(i);
    }

    // Read the goal pose
    xd_kdl_ = *rt_goal_pose_buffer_.readFromRT()->get();

    // Read the marker pose
    if (marker_found_) {
        T_cam_marker_ = *rt_marker_pose_buffer_.readFromRT()->get();

        // Desired pose in base frame (update only if the detection changed)
        if (pose_detected_) {
            solver_optical_->computeFK(q_kdl_, T_base_cam_); // camera pose
            KDL::Frame T_base_marker = T_base_cam_ * T_cam_marker_;

            // Keep only yaw relative to the base frame
            double roll, pitch, yaw;
            T_base_marker.M.GetRPY(roll, pitch, yaw);
            T_base_marker.M = KDL::Rotation::RPY(0.0, 0.0, yaw);

            // Apply the desired gripper orientation relative to the marker
            marker_pose_base_ = T_base_marker * T_marker_goal_;

            publish_marker_pose(time);
        }
    }

    // Current pose of the end-effector using forward kinematics
    int fk_ok = solver_->computeFK(q_kdl_, x_kdl_);

    // Error handling for forward kinematics computation
    if (fk_ok < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "Forward kinematics computation failed");
        return controller_interface::return_type::ERROR;
    } else if (fk_ok == 0) { // Publish current end-effector pose
        publish_current_pose(time);
    }

    // Compute the postion error between the current pose and the desired pose
    xe_kdl_ = KDL::diff(x_kdl_, xd_kdl_);

    // Get dynamics parameters and Jacobian
    solver_->compute_dyn_params(q_kdl_, q_dot_kdl_, M_kdl_, G_kdl_, C_kdl_);
    solver_->compute_jac(q_kdl_, J_kdl_);

    // Copy data to Eigen variables for matrix computations
    M_ = M_kdl_.data;
    G_ = G_kdl_.data;
    C_ = C_kdl_.data;
    J_ = J_kdl_.data;
    q_ = q_kdl_.data;
    q_dot_ = q_dot_kdl_.data;

    xe_(0) = xe_kdl_.vel.x(); xe_(1) = xe_kdl_.vel.y(); xe_(2) = xe_kdl_.vel.z();
    xe_(3) = xe_kdl_.rot.x(); xe_(4) = xe_kdl_.rot.y(); xe_(5) = xe_kdl_.rot.z();

    // Jacobian pseudo-inverse
    solver_->get_damped_pseudo_inverse(J_, J_pinv_);

    // Desired end effector velocity
    xd_dot_ = Kp_.cwiseProduct(xe_);

    // Joint velocity command
    q_dot_cmd_ = J_pinv_ * xd_dot_;

    // Joint space PD + computed torque to produce attractive torque
    e_dot_ = q_dot_cmd_ - q_dot_;
    u_ = Kd_.cwiseProduct(e_dot_);
    tau_ = M_ * u_ + G_ + C_;
     
    // Send torque commands to the hardware command interface
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        command_interfaces_[i].set_value(tau_(i));
    }
    
    return controller_interface::return_type::OK;
}

CallbackReturn DemoController::on_init() {
    // Get parameters from franka_controllers.yaml
    try {
        joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
        command_interface_types_ = auto_declare<std::vector<std::string>>(
            "command_interfaces", command_interface_types_);
        state_interface_types_ = auto_declare<std::vector<std::string>>(
            "state_interfaces", state_interface_types_);

        root_link_ = auto_declare<std::string>("root_link", root_link_);
        tip_link_ = auto_declare<std::string>("tip_link", tip_link_);
        optical_link_ = auto_declare<std::string>("optical_link", optical_link_);

        // Read the joint gains from the parameters
        p_gains_ = auto_declare<std::vector<double>>("p_gains", p_gains_);
        d_gains_ = auto_declare<std::vector<double>>("d_gains", d_gains_);
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            Kd_(i) = d_gains_.at(i);
        }
        for (std::size_t i = 0; i < NUM_TASK; ++i) {
            Kp_(i) = p_gains_.at(i);
        }
    } 

    catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage (on_init) with message: %s \n", e.what());
        return CallbackReturn::ERROR;
    }
    
    RCLCPP_INFO(get_node()->get_logger(), "Robot initialization done.");
    return CallbackReturn::SUCCESS;
}

CallbackReturn DemoController::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration started");

    // Get the robot description parameter (effort_fr3_arm.urdf.xacro parsed into one URDF as a string)
    // Due to AsyncParametersClient, this has to be in on_configure() method.
    auto parameters_client =
        std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "/robot_state_publisher");
    parameters_client->wait_for_service();
    auto future = parameters_client->get_parameters({"robot_description"});
    auto result = future.get();

    // Check if robot description was retrieved succesfully
    if (!result.empty()) {
        robot_description_ = result[0].value_to_string();
    }
    else {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
        return CallbackReturn::ERROR;
    }

    // Parse URDF string into URDF object
    urdf::Model urdf;
    if (!urdf.initString(robot_description_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse urdf file");
        return CallbackReturn::ERROR;
    }
    else {
        RCLCPP_INFO(get_node()->get_logger(), "Found robot_description");
    }

    marker_pose_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
        "marker_pose", rclcpp::SystemDefaultsQoS(), std::bind(&DemoController::marker_pose_callback,
        this, std::placeholders::_1));

    // Construct a KDL tree object from the URDF
    if (!kdl_parser::treeFromUrdfModel(urdf, tree_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to construct a KDL tree.");
        return CallbackReturn::ERROR;
    }
    else {
        RCLCPP_INFO(get_node()->get_logger(), "Constructed a KDL tree.");
    }

    // Get the KDL chain from KDL tree (for KDL Solver objects)
    if (!tree_.getChain(root_link_, tip_link_, chain_)) {
        kdl_chain_error_print(tip_link_);

        return CallbackReturn::ERROR;
    }
    else {
        kdl_chain_success_print(tip_link_, chain_);
    }

    // Get the KDL chain from base to optical link
    if (!tree_.getChain(root_link_, optical_link_, chain_optical_)) {
        kdl_chain_error_print(optical_link_);

        return CallbackReturn::ERROR;
    }
    else {
        kdl_chain_success_print(optical_link_, chain_optical_);
    }

    // Create a Solver instance
    solver_.reset(new Solver(chain_));
    solver_optical_.reset(new Solver(chain_optical_));

    // Create a subscription for the joint command
    goal_pose_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", rclcpp::SystemDefaultsQoS(), std::bind(&DemoController::goal_pose_callback,
        this, std::placeholders::_1));

    current_pose_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
        "current_pose", rclcpp::QoS(1));

    marker_pose_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
        "marker_pose_base", rclcpp::QoS(1));

    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration done.");
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
DemoController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : command_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

controller_interface::InterfaceConfiguration
DemoController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : state_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

CallbackReturn DemoController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
    updateJointStates();
    elapsed_time_ = 0.0;

    q_kdl_.resize(NUM_JOINTS);
    q_dot_kdl_.resize(NUM_JOINTS);
    M_kdl_.resize(NUM_JOINTS);
    G_kdl_.resize(NUM_JOINTS);
    C_kdl_.resize(NUM_JOINTS);
    J_kdl_.resize(NUM_JOINTS);

    T_cam_marker_ = KDL::Frame::Identity();
    T_base_cam_ = KDL::Frame::Identity();
    T_marker_goal_ = KDL::Frame(KDL::Rotation::EulerZYX(0.0, 0.0, M_PI), KDL::Vector(0.0, 0.0, 0.0));

    // Initialize realtime buffer
    auto xd = std::make_shared<KDL::Frame>();
    xd->p = KDL::Vector(0.55, -0.2, 1.5);
    xd->M = KDL::Rotation::EulerZYX(0.0, 0.0, M_PI);
    rt_goal_pose_buffer_.writeFromNonRT(xd);

    return CallbackReturn::SUCCESS;
}

void DemoController::updateJointStates() {
    // Pre-check array size to avoid bounds checking in loop
    if (state_interfaces_.size() != state_interface_types_.size() * NUM_JOINTS) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid number of state interfaces");
        return;
    }

    // Get the current joint positions
    auto* interfaces = state_interfaces_.data();
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        // Access interfaces directly with pointer arithmetic
        const auto& position_interface = interfaces[2*i];
        const auto& velocity_interface = interfaces[2*i + 1];

        // Interface name comparison
        const auto& pos_name = position_interface.get_interface_name();
        if (pos_name != "position") {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected position interface, but got %s",
                         pos_name.c_str());
            return;
        }
        const auto& vel_name = velocity_interface.get_interface_name();
        if (vel_name != "velocity") {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected velocity interface, but got %s",
                         vel_name.c_str());
            return;
        }
        
        // Direct value assignment
        position_interface_vals_(i) = position_interface.get_value();
        velocity_interface_vals_(i) = velocity_interface.get_value();
    }
}

// Joint command subscriber callback
void DemoController::goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg) {
    auto xd = std::make_shared<KDL::Frame>();

    xd->p = KDL::Vector(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    xd->M = KDL::Rotation::Quaternion(
        msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w);

    rt_goal_pose_buffer_.writeFromNonRT(xd);
}

// Method for publishing current end-effector pose
void DemoController::publish_current_pose(const rclcpp::Time& stamp)
{
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base";

    auto& position = msg.pose.position;
    position.x = x_kdl_.p.x();
    position.y = x_kdl_.p.y();
    position.z = x_kdl_.p.z();

    auto& orientation = msg.pose.orientation;
    x_kdl_.M.GetQuaternion(
        orientation.x, orientation.y, orientation.z, orientation.w);

    current_pose_pub_->publish(msg);
}

// Debug print functions to reduce clutter in controller code
void DemoController::kdl_chain_error_print(const std::string& tip_link) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Failed to get KDL chain from tree: ");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  " << root_link_ << " --> " << tip_link);
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  Tree has " << tree_.getNrOfJoints() << " joints");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  Tree has " << tree_.getNrOfSegments() << " segments");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  The segments are:");

    KDL::SegmentMap segment_map = tree_.getSegments();
    KDL::SegmentMap::iterator it;

    for (it = segment_map.begin(); it != segment_map.end(); it++) {
        RCLCPP_ERROR(get_node()->get_logger(), "    %s", std::string((*it).first).c_str());
    }
}

void DemoController::kdl_chain_success_print(const std::string& tip_link, const KDL::Chain& chain) {
    RCLCPP_INFO(get_node()->get_logger(), "Got kdl chain");

    // debug: print kdl tree and kdl chain
    RCLCPP_INFO(get_node()->get_logger(), "  %s --> %s", root_link_.c_str(), tip_link.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "  Tree has %d joints", tree_.getNrOfJoints());
    RCLCPP_INFO(get_node()->get_logger(), "  Tree has %d segments", tree_.getNrOfSegments());
    RCLCPP_INFO(get_node()->get_logger(), "  The kdl_tree_ segments are:");

    // Print the segments of the KDL tree
    KDL::SegmentMap segment_map = tree_.getSegments();
    KDL::SegmentMap::iterator it;
    for (it = segment_map.begin(); it != segment_map.end(); it++)
    {
    RCLCPP_INFO(get_node()->get_logger(), "    %s", std::string((*it).first).c_str());
    }
    RCLCPP_INFO(get_node()->get_logger(), "  Chain has %d joints", chain.getNrOfJoints());
    RCLCPP_INFO(get_node()->get_logger(), "  Chain has %d segments", chain.getNrOfSegments());
    RCLCPP_INFO(get_node()->get_logger(), "  The kdl_chain_ segments are:");
    for (unsigned int i = 0; i < chain.getNrOfSegments(); i++) {
        const KDL::Segment& segment = chain.getSegment(i);
        RCLCPP_INFO(get_node()->get_logger(), "    %s", segment.getName().c_str());
    }
}

// Marker pose in camera optical frame
void DemoController::marker_pose_callback(const std::shared_ptr<std_msgs::msg::Float64MultiArray> msg) {
    if (msg->data.size() == 0) {
        pose_detected_.store(false);
    }
    else {
        double xx, xy, xz, yx, yy, yz, zx, zy, zz, tx, ty, tz;
        xx = msg->data[0], xy = msg->data[1];  xz = msg->data[2];
        yx = msg->data[3], yy = msg->data[4];  yz = msg->data[5];
        zx = msg->data[6], zy = msg->data[7];  zz = msg->data[8];
        tx = msg->data[9], ty = msg->data[10]; tz = msg->data[11];

        auto T_cam_marker = std::make_shared<KDL::Frame>(
            KDL::Frame(KDL::Rotation(xx, xy, xz, yx, yy, yz, zx, zy, zz), KDL::Vector(tx, ty, tz)));
        rt_marker_pose_buffer_.writeFromNonRT(T_cam_marker);
        pose_detected_.store(true);
        marker_found_.store(true);
    }
}

void DemoController::publish_marker_pose(const rclcpp::Time& time)
{
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = time;
    msg.header.frame_id = "base";

    auto& position = msg.pose.position;
    position.x = marker_pose_base_.p.x();
    position.y = marker_pose_base_.p.y();
    position.z = marker_pose_base_.p.z();

    auto& orientation = msg.pose.orientation;
    marker_pose_base_.M.GetQuaternion(
        orientation.x, orientation.y, orientation.z, orientation.w);

    marker_pose_pub_->publish(msg);
}

}  // namespace final_demo
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(final_demo::DemoController,
                       controller_interface::ControllerInterface)