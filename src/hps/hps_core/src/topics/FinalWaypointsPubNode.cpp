#include "hps_core/topics/FinalWaypointsPubNode.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>

namespace hps
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

// 角度归一化到 (-pi, pi]。
double NormalizeAngle(double angle)
{
    while (angle > kPi)
    {
        angle -= 2.0 * kPi;
    }
    while (angle < -kPi)
    {
        angle += 2.0 * kPi;
    }
    return angle;
}

// pathplanninga Tool::GetCurvature（src/pathplanninga/src/Tool.cpp:290）：
// 曲率 = 4 * 面积 / (边长乘积)，退化时返回 0。
double PointCurvature(const common::Vec3& a, const common::Vec3& b, const common::Vec3& c)
{
    const double ab_x = b.x - a.x;
    const double ab_y = b.y - a.y;
    const double bc_x = c.x - b.x;
    const double bc_y = c.y - b.y;
    const double cross = ab_x * bc_y - ab_y * bc_x;
    const double area = 0.5 * std::fabs(cross);
    const double len_ab = std::hypot(ab_x, ab_y);
    const double len_bc = std::hypot(bc_x, bc_y);
    const double len_ac = std::hypot(c.x - a.x, c.y - a.y);
    if (len_ab < 1e-5 || len_bc < 1e-5 || len_ac < 1e-5 || area < 1e-8)
    {
        return 0.0;
    }
    return 4.0 * area / (len_ab * len_bc * len_ac);
}

} // namespace

FinalWaypointsPubNode::FinalWaypointsPubNode() : common::ManagedNode("final_waypoints_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "FinalWaypointsPubNode has been started.");

    // publish_rate / topic_name 走 ROS 参数（launch 可覆盖，本节点常开用默认值）。
    this->declare_parameter<int>("publish_rate", 10);
    this->declare_parameter<std::string>("topic_name", "/final_waypoints");
    int publish_rate_hz = this->get_parameter("publish_rate").as_int();
    const std::string topic_name = this->get_parameter("topic_name").as_string();
    if (publish_rate_hz <= 0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", publish_rate_hz);
        publish_rate_hz = 10;
    }

    if (!LoadConfig())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load final_waypoints_pub config, use built-in defaults.");
    }
    LoadDelayConfig(publish_rate_hz); // 读取输出延迟配置（final_waypoints_pub.yaml 的 delay 段）

    // 赛道中线采样。失败时降级为空转节点（不发布 /final_waypoints）：
    // 与 PlanningSimulatorNode / TFPubNode 的降级风格一致，且设计文档将"中线缺失"
    // 视为合法显式状态（仿真照常运行），详见 centerline-pipeline-plan.md。
    if (!LoadCenterline())
    {
        RCLCPP_ERROR(this->get_logger(),
            "Centerline unavailable, final_waypoints_pub_node stays idle (no /final_waypoints published). "
            "Check launch.yaml track.name and author the track path in track-editor.");
        return;
    }

    final_waypoints_pub_ = this->create_publisher<autoware_msgs::msg::Lane>(topic_name, 10);
    sim_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&FinalWaypointsPubNode::OnSimOdom, this, std::placeholders::_1));

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / static_cast<double>(publish_rate_hz)));
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&FinalWaypointsPubNode::OnPublishTimer, this));

    RCLCPP_INFO(this->get_logger(), "Publishing %s at %d Hz (%zu centerline points, closed=%d).",
        topic_name.c_str(), publish_rate_hz, centerline_.size(), static_cast<int>(centerline_closed_));
}

bool FinalWaypointsPubNode::LoadConfig()
{
    auto config_opt = LoadPackageYaml("hps_core", "final_waypoints_pub.yaml");
    if (!config_opt)
    {
        return false;
    }
    const YAML::Node config = *config_opt;

    const auto read_double = [&config](const char* section, const char* key, double fallback) {
        const YAML::Node node = config[section][key];
        if (!node.IsDefined())
        {
            return fallback;
        }
        try
        {
            return node.as<double>();
        }
        catch (const std::exception&)
        {
            return fallback;
        }
    };
    const auto read_uint = [&config](const char* section, const char* key, std::size_t fallback) {
        const YAML::Node node = config[section][key];
        if (!node.IsDefined())
        {
            return fallback;
        }
        try
        {
            return node.as<std::size_t>();
        }
        catch (const std::exception&)
        {
            return fallback;
        }
    };

    window_config_.spacing_m = read_double("centerline", "spacing_m", window_config_.spacing_m);
    window_config_.send_point_num = read_uint("window", "send_point_num", window_config_.send_point_num);
    window_config_.off_track_distance_m =
        read_double("window", "off_track_distance_m", window_config_.off_track_distance_m);
    window_config_.max_visible_distance_m =
        read_double("visibility", "max_distance_m", window_config_.max_visible_distance_m);
    window_config_.visible_fov_deg =
        read_double("visibility", "fov_deg", window_config_.visible_fov_deg);

    if (window_config_.spacing_m <= 0.0 || window_config_.send_point_num == 0 ||
        window_config_.off_track_distance_m <= 0.0 ||
        window_config_.max_visible_distance_m <= 0.0 || window_config_.visible_fov_deg <= 0.0 ||
        window_config_.visible_fov_deg > 360.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid window config, use built-in defaults.");
        window_config_ = WindowConfig{};
        return false;
    }
    return true;
}

bool FinalWaypointsPubNode::LoadCenterline()
{
    const auto [ok, error] = track_.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "TrackProvider load failed: %s", error.c_str());
        return false;
    }

    const common::CenterLine sampled = track_.SampleCenterLine(window_config_.spacing_m, common::Frame::Map);
    // 点数过少（stub 占位 path 且无 mid_points 降级）视为无可用中线：
    // 合法显式状态（校验器警告非错误），节点降级为空转。
    if (sampled.points.size() < 10)
    {
        RCLCPP_WARN(this->get_logger(),
            "SampleCenterLine returned %zu points (< 10), centerline is effectively missing; "
            "author the track path in track-editor.",
            sampled.points.size());
        return false;
    }

    centerline_ = sampled.points;
    centerline_closed_ = sampled.closed;

    // 预计算每点切向航向（map 系）与平滑曲率，避免发布周期重复计算。
    const std::ptrdiff_t n = static_cast<std::ptrdiff_t>(centerline_.size());
    heading_map_.resize(static_cast<std::size_t>(n));
    curvature_smoothed_.resize(static_cast<std::size_t>(n));

    // pathplanninga Tool::GetHeading：航向 = atan2(c - a)，即前一点指向后一点的切向。
    for (std::ptrdiff_t i = 0; i < n; ++i)
    {
        const common::Vec3 prev = PointAt(i - 1);
        const common::Vec3 next = PointAt(i + 1);
        heading_map_[static_cast<std::size_t>(i)] = std::atan2(next.y - prev.y, next.x - prev.x);
    }

    // 平滑曲率：滑窗 30 点 + 逐点限幅 prev±0.05，整体夹 [0, 0.7]
    // （镜像 pathplanninga SendPath 的 PlanningBasic.cpp:971-987）。
    constexpr double kCurvatureMax = 0.7;
    constexpr std::ptrdiff_t kWindow = 30;
    double prev_curvature = 0.0;
    for (std::ptrdiff_t i = 0; i < n; ++i)
    {
        const double mi = prev_curvature + 0.05;
        const double ma = prev_curvature - 0.05;
        double smooth = 0.0;
        std::size_t count = 0;
        for (std::ptrdiff_t k = std::max<std::ptrdiff_t>(0, i - kWindow);
             k <= std::min<std::ptrdiff_t>(n - 1, i + kWindow); ++k)
        {
            const common::Vec3 p = PointAt(k - 1);
            const common::Vec3 c = PointAt(k);
            const common::Vec3 q = PointAt(k + 1);
            const double tmp = std::min(PointCurvature(p, c, q), kCurvatureMax);
            smooth += std::max(std::min(tmp, mi), ma);
            ++count;
        }
        smooth /= static_cast<double>(count);
        curvature_smoothed_[static_cast<std::size_t>(i)] = smooth;
        prev_curvature = smooth;
    }

    return true;
}

void FinalWaypointsPubNode::OnReset()
{
    // 全局 RESET：重读 TrackProvider 并重采样 map 系中线（TrackA 随机化后 map 原点跟随新车位）。
    if (!LoadCenterline())
    {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to reload centerline on reset, keeping previous centerline.");
    }
}

common::Vec3 FinalWaypointsPubNode::PointAt(std::ptrdiff_t index) const
{
    const std::ptrdiff_t n = static_cast<std::ptrdiff_t>(centerline_.size());
    if (n == 0)
    {
        return {};
    }
    std::ptrdiff_t i = index;
    if (centerline_closed_)
    {
        i %= n;
        if (i < 0)
        {
            i += n;
        }
    }
    else
    {
        i = std::clamp(i, static_cast<std::ptrdiff_t>(0), n - 1);
    }
    const auto& p = centerline_[static_cast<std::size_t>(i)];
    return common::Vec3{p.x, p.y, p.z};
}

void FinalWaypointsPubNode::OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_sim_pose_ = msg->pose.pose;
    has_latest_sim_pose_ = true;
    latest_sim_stamp_ = msg->header.stamp;
    has_latest_sim_stamp_ = true;
}

void FinalWaypointsPubNode::OnPublishTimer()
{
    if (ShouldShutdown())
    {
        return;
    }

    geometry_msgs::msg::Pose sim_pose;
    rclcpp::Time sim_stamp;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_latest_sim_pose_)
        {
            return;
        }
        sim_pose = latest_sim_pose_;
        sim_stamp = latest_sim_stamp_;
    }

    // /sim/odom 提供 world 系位姿，转成 map 系（与 PlanningSimulatorNode 一致）。
    const common::Transform t = track_.GetTransform(common::Frame::World, common::Frame::Map);
    const common::Vec3 car_map = common::Apply(
        t, common::Vec3{sim_pose.position.x, sim_pose.position.y, sim_pose.position.z});

    // 车头朝向转到 map 系，供可视范围和路径方向过滤。
    const common::Quaternion q_odom{
        sim_pose.orientation.x, sim_pose.orientation.y, sim_pose.orientation.z, sim_pose.orientation.w};
    const common::Vec3 heading_map = common::QuatRotate(t.rotation, common::QuatRotate(q_odom, common::Vec3{1.0, 0.0, 0.0}));
    const double car_yaw_map = std::atan2(heading_map.y, heading_map.x);

    autoware_msgs::msg::Lane lane;
    if (BuildWindow(car_map, car_yaw_map, lane))
    {
        // 延迟语义要求 sim 源戳：delay 启用时 header.stamp 从墙钟改为 odom sim 戳。
        if (delay_cfg_.delay_s() > 0.0)
        {
            lane.header.stamp = sim_stamp;
        }
        PublishFinalWaypoints(lane, sim_stamp);
    }
}

bool FinalWaypointsPubNode::BuildWindow(const common::Vec3& car_map, double car_yaw_map,
    autoware_msgs::msg::Lane& out)
{
    const std::ptrdiff_t n = static_cast<std::ptrdiff_t>(centerline_.size());
    if (n == 0)
    {
        return false;
    }

    const double half_visible_fov_rad = window_config_.visible_fov_deg * kPi / 360.0;

    // 最近点搜索：先找全局最近点用于偏离赛道判断，再从车辆可视范围内
    // 选择行驶方向一致且距离最近的点作为路径起点。
    double best_distance = std::numeric_limits<double>::max();
    std::ptrdiff_t start_index = 0;
    double start_distance = std::numeric_limits<double>::max();
    bool found_start = false;

    for (std::ptrdiff_t i = 0; i < n; ++i)
    {
        const auto& p = centerline_[static_cast<std::size_t>(i)];
        const double dx = p.x - car_map.x;
        const double dy = p.y - car_map.y;
        const double distance = std::hypot(dx, dy);
        if (distance < best_distance)
        {
            best_distance = distance;
        }

        const double forward = dx * std::cos(car_yaw_map) + dy * std::sin(car_yaw_map);
        const double point_angle = std::atan2(dy, dx);
        const double point_angle_error = std::fabs(NormalizeAngle(point_angle - car_yaw_map));
        const bool visible = distance <= window_config_.max_visible_distance_m && forward > 0.0 &&
            point_angle_error <= half_visible_fov_rad;
        const bool direction_matches =
            std::cos(NormalizeAngle(heading_map_[static_cast<std::size_t>(i)] - car_yaw_map)) > 0.0;
        if (visible && direction_matches && distance < start_distance)
        {
            start_distance = distance;
            start_index = i;
            found_start = true;
        }
    }

    // 偏离赛道：发空 Lane，让下游停止（消费端已支持空 Lane = 停车）。
    if (best_distance > window_config_.off_track_distance_m)
    {
        out.waypoints.clear();
        return true;
    }

    // 没有方向一致的可视起点时发布空 Lane，避免倒向另一条可见赛道线。
    if (!found_start)
    {
        out.waypoints.clear();
        return true;
    }

    window_start_index_ = static_cast<std::size_t>(start_index);

    // 距离约束最多允许的采样点数，再与配置的点数约束取最小值。
    const std::size_t distance_limited_point_num =
        static_cast<std::size_t>(std::floor(window_config_.max_visible_distance_m /
            window_config_.spacing_m)) + 1;
    const std::size_t point_num = std::min(window_config_.send_point_num, distance_limited_point_num);

    // 组装窗口：只沿 path.order 的采样顺序连续取点，遇到不可见点立即停止，
    // 防止可视范围内的另一条赛道线被拼入当前路径。
    out.header.frame_id = "map";
    out.header.stamp = this->get_clock()->now();
    out.waypoints.clear();
    const std::ptrdiff_t start = static_cast<std::ptrdiff_t>(window_start_index_);

    for (std::size_t cnt = 0; cnt < point_num; ++cnt)
    {
        std::ptrdiff_t index = start + static_cast<std::ptrdiff_t>(cnt);
        if (centerline_closed_)
        {
            index %= n;
            if (index < 0)
            {
                index += n;
            }
        }
        else if (index >= n)
        {
            break;
        }

        const auto& p = centerline_[static_cast<std::size_t>(index)];
        const double dx = p.x - car_map.x;
        const double dy = p.y - car_map.y;
        const double distance = std::hypot(dx, dy);
        const double forward = dx * std::cos(car_yaw_map) + dy * std::sin(car_yaw_map);
        const double point_angle = std::atan2(dy, dx);
        if (distance > window_config_.max_visible_distance_m || forward <= 0.0 ||
            std::fabs(NormalizeAngle(point_angle - car_yaw_map)) > half_visible_fov_rad)
        {
            break;
        }

        autoware_msgs::msg::Waypoint waypoint;
        waypoint.pose.pose.position.x = p.x;
        waypoint.pose.pose.position.y = p.y;
        waypoint.pose.pose.position.z = curvature_smoothed_[static_cast<std::size_t>(index)];
        const double yaw = heading_map_[static_cast<std::size_t>(index)];
        waypoint.pose.pose.orientation.x = 0.0;
        waypoint.pose.pose.orientation.y = 0.0;
        waypoint.pose.pose.orientation.z = std::sin(yaw * 0.5);
        waypoint.pose.pose.orientation.w = std::cos(yaw * 0.5);
        waypoint.change_flag = 0;
        out.waypoints.push_back(waypoint);
    }

    return !out.waypoints.empty();
}

void FinalWaypointsPubNode::PublishFinalWaypoints(const autoware_msgs::msg::Lane& msg,
                                                  const rclcpp::Time& ref_stamp)
{
    // 输出延迟：release 以 odom 的 sim 戳为基准（消息戳 = 源戳，不改写）；
    // 放行参考钟用节点时钟（use_sim_time 下即 sim 时间，暂停时定时器/时钟同步冻结）。
    const rclcpp::Time release_stamp =
        ref_stamp + rclcpp::Duration::from_seconds(delay_cfg_.delay_s());
    delay_pub_.Push(msg, release_stamp);
    if (const auto* due = delay_pub_.GetDue(this->now()))
    {
        final_waypoints_pub_->publish(*due);
    }
}

bool FinalWaypointsPubNode::LoadDelayConfig(int publish_rate_hz)
{
    auto config_opt = LoadPackageYaml("hps_core", "final_waypoints_pub.yaml");
    if (config_opt)
    {
        delay_cfg_ = common::ParseDelayConfig(*config_opt);
    }
    delay_pub_.Configure(delay_cfg_.delay_s(), publish_rate_hz);
    RCLCPP_INFO(this->get_logger(), "Output delay: %s (%.0f ms).",
        delay_cfg_.delay_s() > 0.0 ? "enabled" : "disabled", delay_cfg_.fixed_ms);
    return true;
}

} // namespace hps
