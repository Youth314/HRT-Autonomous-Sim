#pragma once

#include <gz/sim/System.hh>

#include <cstdint>
#include <fstream>
#include <string>

#include <sdf/Element.hh>

#include "hps_gazebo/racecar/RacecarData.hpp"

// 负责调试快照 CSV 的配置、落盘和资源管理。
// 该类只做序列化输出，不参与控制计算。
class DebugSnapshotWriter
{
public:
    ~DebugSnapshotWriter();

    // 从 SDF 读取调试配置并尝试初始化文件输出。
    void Configure(const sdf::ElementPtr &sdf,
                   const std::string &logDir,
                   bool enabledFromLaunch);

    // 写入单帧快照。
    void Write(const gz::sim::UpdateInfo &info,
               const RacecarDebugSnapshot &snapshot,
               RacecarState state);

    // 主动关闭输出流（重复调用安全）。
    void Close();

private:
    void Initialize();

    bool enabled_{false};
    std::string logDir_;

    std::string outputDir_{"./debug_snapshots"};
    std::string outputName_{""};
    std::uint64_t decimation_{1};
    std::uint64_t maxRows_{200000};
    std::uint64_t maxFileSizeBytes_{200ULL * 1024ULL * 1024ULL};
    bool flushEveryStep_{true};

    std::uint64_t stepCounter_{0};
    std::uint64_t writtenRows_{0};
    std::ofstream stream_;
};
