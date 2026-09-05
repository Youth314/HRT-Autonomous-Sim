#include "has_gazebo/racecar/control/DebugSnapshotWriter.h"

#include "has_gazebo/gz_log.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>

DebugSnapshotWriter::~DebugSnapshotWriter()
{
    this->Close();
}

void DebugSnapshotWriter::Configure(const sdf::ElementPtr &sdf,
                                    const std::string &logDir,
                                    bool enabledFromLaunch)
{
    this->Close(); // 先关闭之前的文件（如果有的话），确保资源正确释放

    this->logDir_ = logDir;
    this->enabled_ = enabledFromLaunch;

    if(!sdf)
        return;

    // 从 SDF 读取配置项
    this->outputDir_ = sdf->Get<std::string>("debug_snapshot_output_dir", this->outputDir_).first;
    this->outputName_ = sdf->Get<std::string>("debug_snapshot_output_name", this->outputName_).first;
    this->decimation_ = sdf->Get<std::uint64_t>("debug_snapshot_decimation", this->decimation_).first;
    this->maxRows_ = sdf->Get<std::uint64_t>("debug_snapshot_max_rows", this->maxRows_).first;
    const std::uint64_t maxFileSizeMb = sdf->Get<std::uint64_t>(
        "debug_snapshot_max_file_size_mb",
        this->maxFileSizeBytes_ / (1024ULL * 1024ULL)).first;
    this->maxFileSizeBytes_ = maxFileSizeMb * 1024ULL * 1024ULL;
    this->flushEveryStep_ = sdf->Get<bool>("debug_snapshot_flush_every_step", this->flushEveryStep_).first;

    // 初始化输出文件
    this->Initialize();
}

void DebugSnapshotWriter::Initialize()
{
    if(!this->enabled_)
        return;

    namespace fs = std::filesystem;

    // 如果 outputDir 是相对路径，则将其解析为相对于 logDir_ 的路径，如果 logDir_ 也没有，则相对于当前工作目录。
    fs::path outputDir(this->outputDir_);
    if(outputDir.is_relative())
    {
        if(!this->logDir_.empty())
            outputDir = fs::path(this->logDir_) / outputDir;
        else
            outputDir = fs::current_path() / outputDir;
    }

    // 尝试创建输出目录，如果失败则禁用快照功能并输出警告，但不抛异常，以免影响仿真正常运行。
    std::error_code ec;
    fs::create_directories(outputDir, ec);
    if(ec)
    {
        ignwarn << "Failed to create debug snapshot directory: " << outputDir
                << ", error: " << ec.message() << std::endl;
        this->enabled_ = false;
        return;
    }

    // 如果 outputName 为空，则使用默认命名规则生成一个基于时间戳的文件名，确保每次运行都不会覆盖之前的日志。
    std::string fileName = this->outputName_;
    if(fileName.empty())
    {
        fileName = "racecar_debug_" +
            std::to_string(std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::system_clock::now().time_since_epoch()).count()) + ".csv";
    }

    // 打开输出文件
    const fs::path outputPath = outputDir / fileName;
    this->stream_.open(outputPath, std::ios::out | std::ios::trunc);
    if(!this->stream_.is_open())
    {
        ignwarn << "Failed to open debug snapshot file: " << outputPath << std::endl;
        this->enabled_ = false;
        return;
    }

    // 写入 CSV 头部
    this->stepCounter_ = 0;
    this->writtenRows_ = 0;
    this->stream_
        << "sim_time,dt,racecar_state,"
        << "cmd_speed,cmd_steering,"
        << "wheel_fl_steer,wheel_fr_steer,wheel_rl_steer,wheel_rr_steer,"
        << "wheel_fl_speed,wheel_fr_speed,wheel_rl_speed,wheel_rr_speed,"
        << "tire_fl_fx,tire_fr_fx,tire_rl_fx,tire_rr_fx,"
        << "tire_fl_fy,tire_fr_fy,tire_rl_fy,tire_rr_fy,"
        << "x,y,z,yaw,x_vel,y_vel,yaw_rate\n";
    this->stream_.flush();
    ignmsg << "Debug snapshot CSV enabled: " << outputPath << std::endl;
}

void DebugSnapshotWriter::Write(const gz::sim::UpdateInfo &info,
                                const RacecarDebugSnapshot &snapshot,
                                RacecarState state)
{
    if(!this->enabled_ || !this->stream_.is_open())
        return;

    // 检查抽帧条件
    const std::uint64_t decimation = std::max<std::uint64_t>(1, this->decimation_);
    const std::uint64_t stepIndex = this->stepCounter_++;
    if(stepIndex % decimation != 0) // 只有当 stepIndex 能被 decimation 整除时才写入，达到抽帧效果
        return;

    // 检查行数限制
    if(this->maxRows_ > 0 && this->writtenRows_ >= this->maxRows_)
    {
        ignwarn << "Debug snapshot reached max rows (" << this->maxRows_
                << "), stopping further CSV writes." << std::endl;
        this->enabled_ = false;
        this->Close();
        return;
    }

    // 检查文件大小限制
    const std::streampos currentPos = this->stream_.tellp();
    if(currentPos >= 0 &&
       this->maxFileSizeBytes_ > 0 &&
       static_cast<std::uint64_t>(currentPos) >= this->maxFileSizeBytes_)
    {
        ignwarn << "Debug snapshot reached max file size ("
                << this->maxFileSizeBytes_ << " bytes), stopping further CSV writes."
                << std::endl;
        this->enabled_ = false;
        this->Close();
        return;
    }

    // 写入 CSV 行
    const double simTime = std::chrono::duration<double>(info.simTime).count();
    this->stream_
        << simTime << ','
        << snapshot.dt << ','
        << ToString(state) << ','
        << snapshot.command.linear_velocity << ','
        << snapshot.command.steering_angle << ','
        << snapshot.wheel_state.front_left.steering_angle << ','
        << snapshot.wheel_state.front_right.steering_angle << ','
        << snapshot.wheel_state.rear_left.steering_angle << ','
        << snapshot.wheel_state.rear_right.steering_angle << ','
        << snapshot.wheel_state.front_left.wheel_speed << ','
        << snapshot.wheel_state.front_right.wheel_speed << ','
        << snapshot.wheel_state.rear_left.wheel_speed << ','
        << snapshot.wheel_state.rear_right.wheel_speed << ','
        << snapshot.tire_forces.front_left.longitudinal_force << ','
        << snapshot.tire_forces.front_right.longitudinal_force << ','
        << snapshot.tire_forces.rear_left.longitudinal_force << ','
        << snapshot.tire_forces.rear_right.longitudinal_force << ','
        << snapshot.tire_forces.front_left.lateral_force << ','
        << snapshot.tire_forces.front_right.lateral_force << ','
        << snapshot.tire_forces.rear_left.lateral_force << ','
        << snapshot.tire_forces.rear_right.lateral_force << ','
        << snapshot.dynamics.x << ','
        << snapshot.dynamics.y << ','
        << snapshot.dynamics.z << ','
        << snapshot.dynamics.yaw << ','
        << snapshot.dynamics.x_vel << ','
        << snapshot.dynamics.y_vel << ','
        << snapshot.dynamics.yaw_rate << '\n';
    ++this->writtenRows_;

    // 根据配置决定是否每步都 flush，确保数据及时落盘但可能影响性能。
    if(this->flushEveryStep_)
        this->stream_.flush();
}

void DebugSnapshotWriter::Close()
{
    if(this->stream_.is_open())
    {
        this->stream_.flush();
        this->stream_.close();
    }
}

