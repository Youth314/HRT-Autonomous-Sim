#pragma once

#include <rclcpp/rclcpp.hpp>
#include <autoware_msgs/msg/command.hpp>

// evdev 原始输入：真正的按键 press / release 事件，支持多键同时检测
#include <linux/input.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <termios.h>

#include <chrono>
#include <cmath>
#include <algorithm>
#include <string>
#include <vector>

// ─────────────────── 可调参数 ───────────────────
static constexpr double TIMER_PERIOD_MS   = 20.0;   // 控制周期 (ms) = 50 Hz

static constexpr double MAX_FORWARD_VEL   = 20.0;   // 最高前进速度 (m/s)
static constexpr double MAX_REVERSE_VEL   = -5.0;   // 最高倒车速度 (m/s)
static constexpr double ACCEL             = 8.0;    // 油门加速度 (m/s²)
static constexpr double BRAKE_DECEL       = 20.0;   // 刹车减速度 (m/s²)
static constexpr double REVERSE_ACCEL     = 4.0;    // 倒车加速度 (m/s²)
static constexpr double COAST_DECEL       = 8.0;    // 滑行减速度 (m/s²)
static constexpr double ESTOP_DECEL       = 40.0;   // 紧急制动减速度 (m/s²)

static constexpr double MAX_STEERING      = 30.0;    // 最大转角 (degrees)
static constexpr double STEER_RATE        = 20;    // 打方向盘速率 (degrees/s)
static constexpr double STEER_RETURN_RATE = 15;    // 方向盘回正速率 (degrees/s)
// ────────────────────────────────────────────────

class KeyboardControlNode : public rclcpp::Node
{
public:
    KeyboardControlNode() : Node("keyboard_control_node")
    {
        publisher_ = this->create_publisher<autoware_msgs::msg::Command>("/command", 10);

        // 打开所有 evdev 键盘设备（需要 input 组权限或 root）
        openAllKeyboards();
        if (evdev_fds_.empty())
        {
            RCLCPP_FATAL(this->get_logger(),
                "Cannot open any keyboard evdev device. "
                "Please run: sudo usermod -aG input $USER  (then re-login)");
            rclcpp::shutdown();
            return;
        }
        // 禁用终端回显，按键不会打印到屏幕
        configureTerminal();

        RCLCPP_INFO(this->get_logger(), "=== Keyboard Racing Control (evdev) ===");
        RCLCPP_INFO(this->get_logger(), "W: accelerate  S: brake/reverse");
        RCLCPP_INFO(this->get_logger(), "A: steer left  D: steer right");
        RCLCPP_INFO(this->get_logger(), "Space: emergency stop  Q: quit");

        timer_ = this->create_wall_timer(
            std::chrono::duration<double, std::milli>(TIMER_PERIOD_MS),
            std::bind(&KeyboardControlNode::timerCallback, this)
        );
    }

    ~KeyboardControlNode()
    {
        restoreTerminal();
        for (int fd : evdev_fds_) close(fd);
    }

private:
    rclcpp::Publisher<autoware_msgs::msg::Command>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<int> evdev_fds_;  // 同时监听所有匹配的键盘设备
    struct termios oldt_;

    // ── 按键状态（由真实的 press/release 事件维护，无需超时推断）──
    bool key_w_pressed_     = false;
    bool key_s_pressed_     = false;
    bool key_a_pressed_     = false;
    bool key_d_pressed_     = false;
    bool emergency_stop_    = false;

    // ── 车辆运动状态 ──
    double velocity_    = 0.0;
    double steer_angle_ = 0.0;

    // ─────────── 扫描 /dev/input/event*，打开所有真实物理键盘 ───────────
    // 判断依据：同时具备 EV_KEY + EV_LED（有 CapsLock 等指示灯）且含有 KEY_W
    // 同时监听多个键盘，内置/外接都生效，不再有「选错设备」的问题
    void openAllKeyboards()
    {
        RCLCPP_INFO(this->get_logger(), "Scanning /dev/input/event* for keyboards ...");
        for (int i = 0; i < 32; i++)
        {
            std::string path = "/dev/input/event" + std::to_string(i);
            int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
            if (fd < 0) continue;

            char name[256] = "unknown";
            ioctl(fd, EVIOCGNAME(sizeof(name)), name);

            uint8_t evBits[(EV_MAX + 7) / 8] = {};
            if (ioctl(fd, EVIOCGBIT(0, sizeof(evBits)), evBits) < 0) { close(fd); continue; }

            bool hasKey = evBits[EV_KEY / 8] & (1 << (EV_KEY % 8));
            bool hasLed = evBits[EV_LED / 8] & (1 << (EV_LED % 8));

            uint8_t keyBits[(KEY_MAX + 7) / 8] = {};
            if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keyBits)), keyBits) < 0) { close(fd); continue; }
            bool hasKeyW = keyBits[KEY_W / 8] & (1 << (KEY_W % 8));

            // 真实键盘：EV_KEY + EV_LED + KEY_W
            if (hasKey && hasLed && hasKeyW)
            {
                evdev_fds_.push_back(fd);
            }
            else
            {
                close(fd);
            }
        }
        RCLCPP_INFO(this->get_logger(),
            "Listening on %zu keyboard device(s).", evdev_fds_.size());
    }

    // ─────────────────────── 主循环 ───────────────────────
    void timerCallback()
    {
        const double dt = TIMER_PERIOD_MS / 1000.0;

        // 1. 轮询所有键盘设备，读取全部待处理的 evdev 事件（非阻塞）
        struct input_event ev;
        for (int fd : evdev_fds_)
        {
        while (read(fd, &ev, sizeof(ev)) == sizeof(ev))
        {
            if (ev.type != EV_KEY) continue;
            bool pressed = (ev.value == 1);  // 0=release, 1=press, 2=repeat
            if (ev.value == 2) continue;     // 忽略系统重复事件

            switch (ev.code)
            {
                case KEY_W: key_w_pressed_ = pressed; break;
                case KEY_S: key_s_pressed_ = pressed; break;
                case KEY_A: key_a_pressed_ = pressed; break;
                case KEY_D: key_d_pressed_ = pressed; break;
                case KEY_SPACE:
                    if (pressed)
                    {
                        emergency_stop_ = true;
                        key_w_pressed_ = key_s_pressed_ = key_a_pressed_ = key_d_pressed_ = false;
                    }
                    break;
                case KEY_Q:
                    if (pressed)
                    {
                        RCLCPP_INFO(this->get_logger(), "Quit.");
                        rclcpp::shutdown();
                        return;
                    }
                    break;
                default: break;
            }
        }
        } // end for each fd

        // 任意行驶键按下时解除紧急制动
        if (key_w_pressed_ || key_s_pressed_) emergency_stop_ = false;

        // 2. 根据按键状态更新速度和转角
        updateVelocity(dt);
        updateSteering(dt);

        // 3. 发布
        autoware_msgs::msg::Command msg;
        msg.speed = velocity_;
        msg.angle  = steer_angle_;
        publisher_->publish(msg);
    }

    // ─────────── 速度积分 ───────────
    void updateVelocity(double dt)
    {
        bool accel = key_w_pressed_ && !key_s_pressed_;
        bool brake = key_s_pressed_ && !key_w_pressed_;
        // W+S 同时按 → 冲突，视为松油门

        if (emergency_stop_)
        {
            velocity_ = moveToward(velocity_, 0.0, ESTOP_DECEL * dt);
        }
        else if (accel)
        {
            velocity_ += ACCEL * dt;
        }
        else if (brake)
        {
            if (velocity_ > 0.01)
                velocity_ -= BRAKE_DECEL * dt;   // 正在前进 → 刹车
            else
                velocity_ -= REVERSE_ACCEL * dt; // 已停止 → 倒车
        }
        else
        {
            velocity_ = moveToward(velocity_, 0.0, COAST_DECEL * dt); // 松油门滑行
        }

        velocity_ = std::clamp(velocity_, MAX_REVERSE_VEL, MAX_FORWARD_VEL);
    }

    // ─────────── 转角积分 ───────────
    void updateSteering(double dt)
    {
        bool left  = key_a_pressed_ && !key_d_pressed_;
        bool right = key_d_pressed_ && !key_a_pressed_;
        // A+D 同时按 → 冲突，视为松键回正

        if (left)
            steer_angle_ += STEER_RATE * dt;
        else if (right)
            steer_angle_ -= STEER_RATE * dt;
        else
            steer_angle_ = moveToward(steer_angle_, 0.0, STEER_RETURN_RATE * dt);

        steer_angle_ = std::clamp(steer_angle_, -MAX_STEERING, MAX_STEERING);
    }

    static double moveToward(double value, double target, double step)
    {
        if (value < target) return std::min(value + step, target);
        if (value > target) return std::max(value - step, target);
        return target;
    }

    void configureTerminal()
    {
        tcgetattr(STDIN_FILENO, &oldt_);
        struct termios newt = oldt_;
        newt.c_lflag &= ~(ICANON | ECHO);  // 关闭行缓冲和回显
        tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    }

    void restoreTerminal()
    {
        tcflush(STDIN_FILENO, TCIFLUSH);   // 丢弃还未被读走的输入缓冲
        tcsetattr(STDIN_FILENO, TCSANOW, &oldt_);
    }
};
