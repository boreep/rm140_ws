#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <thread>
#include <array>
#include <map>

#include "rclcpp/rclcpp.hpp"
#include "rm_ros_interfaces/msg/handangle.hpp"
#include "rm_ros_interfaces/msg/handforce.hpp"
#include "rm_ros_interfaces/msg/handspeed.hpp"
#include "rm_ros_interfaces/msg/handstatus.hpp"
#include "my_interfaces/msg/header_float32.hpp" 

using namespace std::chrono_literals;

// ================= 配置区域 =================

static const std::array<int16_t, 6> HAND_INIT_ANGLE = {226, 10022, 9781, 10138, 9884, 9000};
static const std::array<uint16_t, 6> HAND_INIT_POS = {0, 0, 0, 0, 0, 65535};

// [Min, Max]
static const int16_t HAND_ANGLE_LIMITS[6][2] = {
    {3676, 226},
    {17837, 10022},
    {17606, 9781},
    {17654, 10138},
    {17486, 9884},
    {0, 9000} // 第6维固定
};

static const uint16_t HAND_POS_LIMITS[6][2] = {
    {0, 40000},
    {0, 35000},
    {0, 34500},
    {0, 35000},
    {0, 35000},
    {0, 65535} // 第6维固定
};


class Gripper2HandController : public rclcpp::Node {
public:
    Gripper2HandController() : Node("gripper2hand_controller") {
        // 1. 声明参数
        // 【移除】arm_side 参数
        this->declare_parameter<std::string>("gripper_sub_topic", "gripper_cmd");
        this->declare_parameter<double>("rate_hz", 20.0);

        // 力控参数
        this->declare_parameter<double>("force_limit", 300.0);       
        this->declare_parameter<double>("integration_gain", 1.5);    
        this->declare_parameter<double>("recovery_gain", 0.2);       
        this->declare_parameter<int>("input_tolerance", 4096);       

        // 2. 获取参数
        std::string gripper_topic_name;
        this->get_parameter("gripper_sub_topic", gripper_topic_name);
        this->get_parameter("rate_hz", rate_hz);

        this->get_parameter("force_limit", force_limit_);
        this->get_parameter("integration_gain", integration_gain_);
        this->get_parameter("recovery_gain", recovery_gain_);
        this->get_parameter("input_tolerance", input_tolerance_);

        RCLCPP_INFO(this->get_logger(), "正在启动灵巧手控制器...");
        RCLCPP_INFO(this->get_logger(), "力控参数: Limit=%.1f, Gain=%.2f, Recovery=%.2f, Tol=%d", 
                    force_limit_, integration_gain_, recovery_gain_, input_tolerance_);

        // 3. 设置 QoS
        rclcpp::QoS qos(1);

        // 4. 创建发布者 (使用相对路径，命名空间由 launch 文件决定)
        pub_pos_ = this->create_publisher<rm_ros_interfaces::msg::Handangle>(
            "rm_driver/set_hand_follow_pos_cmd", qos);
        pub_angle_ = this->create_publisher<rm_ros_interfaces::msg::Handangle>(
            "rm_driver/set_hand_follow_angle_cmd", qos);
        pub_speed_ = this->create_publisher<rm_ros_interfaces::msg::Handspeed>(
            "rm_driver/set_hand_speed_cmd", qos);
        pub_force_ = this->create_publisher<rm_ros_interfaces::msg::Handforce>(
            "rm_driver/set_hand_force_cmd", qos);

        // 5. 创建订阅者
        sub_status_ = this->create_subscription<rm_ros_interfaces::msg::Handstatus>(
            "rm_driver/udp_hand_status", qos,
            std::bind(&Gripper2HandController::hand_status_callback, this, std::placeholders::_1));

        // 订阅手爪指令 (也是相对路径，如果在 ns 下，即为 /ns/gripper_cmd)
        sub_gripper_ = this->create_subscription<my_interfaces::msg::HeaderFloat32>(
            gripper_topic_name, qos,
            std::bind(&Gripper2HandController::gripper_cmd_callback, this, std::placeholders::_1));

        // 初始化内部状态
        cmd_hand_angles_ = HAND_INIT_ANGLE;
        cmd_hand_pos_ = HAND_INIT_POS;
        has_received_gripper_cmd_ = false;

        // 初始化力控状态
        locked_target_pos_.fill(0);
        accumulated_backoff_.fill(0.0);
        fb_hand_force_.fill(0);

        // 6. 执行硬件初始化
        init_hand_controller();

        // 7. 创建定时器
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / rate_hz),
            std::bind(&Gripper2HandController::control_loop, this));
        
        RCLCPP_INFO(this->get_logger(), "------------------------------------------");
        RCLCPP_INFO(this->get_logger(), "ROHand 力控节点已启动");
        RCLCPP_INFO(this->get_logger(), "话题命名空间将由 Launch 文件指定");
        RCLCPP_INFO(this->get_logger(), "------------------------------------------");
    }

private:
    // 成员变量
    // 【移除】std::string arm_side_; 
    double rate_hz;
    
    std::array<int16_t, 6> cmd_hand_angles_;
    std::array<uint16_t, 6> cmd_hand_pos_;
    
    double q_des_gripper_ = 0.0;
    bool has_received_gripper_cmd_ = false;

    // 力控参数
    double force_limit_;
    double integration_gain_;
    double recovery_gain_;
    int input_tolerance_;
    
    // 力控状态变量
    std::array<uint16_t, 6> locked_target_pos_; 
    std::array<double, 6> accumulated_backoff_;

    // Feedback buffers
    std::array<uint16_t, 6> fb_hand_angle_; 
    std::array<uint16_t, 6> fb_hand_pos_;   
    std::array<uint16_t, 6> fb_hand_state_; 
    std::array<uint16_t, 6> fb_hand_force_; 
    uint16_t fb_hand_err_ = 0;

    // ROS 对象
    rclcpp::Publisher<rm_ros_interfaces::msg::Handangle>::SharedPtr pub_pos_;
    rclcpp::Publisher<rm_ros_interfaces::msg::Handangle>::SharedPtr pub_angle_;
    rclcpp::Publisher<rm_ros_interfaces::msg::Handspeed>::SharedPtr pub_speed_;
    rclcpp::Publisher<rm_ros_interfaces::msg::Handforce>::SharedPtr pub_force_;
    
    rclcpp::Subscription<rm_ros_interfaces::msg::Handstatus>::SharedPtr sub_status_;
    rclcpp::Subscription<my_interfaces::msg::HeaderFloat32>::SharedPtr sub_gripper_;
    
    rclcpp::TimerBase::SharedPtr timer_;

    void init_hand_controller() {
        std::this_thread::sleep_for(0.5s);
        RCLCPP_INFO(this->get_logger(), "初始化灵巧手参数...");

        auto pos_msg = rm_ros_interfaces::msg::Handangle();
        for(int i=0; i<6; ++i) {
             pos_msg.hand_angle[i] = static_cast<int16_t>(cmd_hand_pos_[i]);
        }
        pos_msg.block = false; 
        pub_pos_->publish(pos_msg);

        RCLCPP_INFO(this->get_logger(), "初始角度指令已发送");
        std::this_thread::sleep_for(1.0s);

        auto force_msg = rm_ros_interfaces::msg::Handforce();
        force_msg.hand_force = 400;
        pub_force_->publish(force_msg);

        auto speed_msg = rm_ros_interfaces::msg::Handspeed();
        speed_msg.hand_speed = 200;
        pub_speed_->publish(speed_msg);
    }

    void hand_status_callback(const rm_ros_interfaces::msg::Handstatus::SharedPtr msg) {
        fb_hand_angle_ = msg->hand_angle;
        fb_hand_pos_   = msg->hand_pos;
        fb_hand_state_ = msg->hand_state; 
        fb_hand_force_ = msg->hand_force;
        fb_hand_err_   = msg->hand_err;

        if (fb_hand_err_ != 0) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "警告: 灵巧手系统报错 (Code: %u)", fb_hand_err_);
        }
    }

    void gripper_cmd_callback(const my_interfaces::msg::HeaderFloat32::SharedPtr msg) {
        if (std::isnan(msg->data)) {
            return;
        }
        q_des_gripper_ = msg->data;
        has_received_gripper_cmd_ = true;
    }

    // 辅助函数：插值计算目标位置
    std::array<uint16_t, 6> gripper2handpos(double gripper_trigger) {
        double trigger = std::clamp(gripper_trigger, 0.0, 1.0);

        // 【修正】必须初始化，否则是随机值
        std::array<uint16_t, 6> target_pos;
        target_pos.fill(0); 

        for (int i = 0; i < 5; ++i) {
            float p_min = static_cast<float>(HAND_POS_LIMITS[i][0]);
            float p_max = static_cast<float>(HAND_POS_LIMITS[i][1]);

            // 线性插值
            float pos = p_min + (p_max - p_min) * trigger;
            target_pos[i] = static_cast<uint16_t>(pos);
        }
        return target_pos;
    }

    void control_loop() {
        if (!has_received_gripper_cmd_) return;

        // 1. 获取当前手爪指令对应的“期望原始位置”
        std::array<uint16_t, 6> raw_target_pos = gripper2handpos(q_des_gripper_);
        
        auto pos_msg = rm_ros_interfaces::msg::Handangle();
        double dt = 1.0 / rate_hz; 

        // 3. 遍历前5个手指进行力控计算
        for (int i = 0; i < 5; ++i) {
            // --- 第一阶段：输入阈值判断 ---
            uint16_t raw_input = raw_target_pos[i];
            uint16_t locked_target = locked_target_pos_[i];
            
            int diff = std::abs(static_cast<int>(raw_input) - static_cast<int>(locked_target));
            double current_base_target;

            if (diff > input_tolerance_) {
                locked_target_pos_[i] = raw_input;
                accumulated_backoff_[i] = 0.0; 
                current_base_target = static_cast<double>(raw_input);
            } else {
                current_base_target = static_cast<double>(locked_target);
            }

            // --- 第二阶段：力控与自动回握 ---
            double active_force = 0.0;
            if (i == 0) {
                double force_0 = static_cast<double>(fb_hand_force_[0]);
                double force_5 = static_cast<double>(fb_hand_force_[5]); 
                active_force = std::max(force_0, force_5);
            } else {
                active_force = static_cast<double>(fb_hand_force_[i]);
            }

            if (active_force > force_limit_) {
                double force_error = active_force - force_limit_;
                double step = force_error * integration_gain_ * dt;
                accumulated_backoff_[i] += step;
            } else {
                if (accumulated_backoff_[i] > 0.0) {
                    double step = recovery_gain_ * dt * 50.0; 
                    accumulated_backoff_[i] -= step;
                    if (accumulated_backoff_[i] < 0.0) accumulated_backoff_[i] = 0.0;
                }
            }

            // --- 第三阶段：计算最终输出 ---
            double final_pos_double = current_base_target - accumulated_backoff_[i];
            
            if (final_pos_double < 0.0) final_pos_double = 0.0;
            if (final_pos_double > 65535.0) final_pos_double = 65535.0;

            pos_msg.hand_angle[i] = static_cast<int16_t>(static_cast<uint16_t>(final_pos_double));
            cmd_hand_pos_[i] = static_cast<uint16_t>(final_pos_double);
        }

        // 第6轴固定
        pos_msg.hand_angle[5] = static_cast<int16_t>(65535); 
        cmd_hand_pos_[5] = 65535;

        pos_msg.block = false; 
        pub_pos_->publish(pos_msg);
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Gripper2HandController>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}