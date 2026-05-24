#pragma once

#include <deque>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "hps_gazebo/racecar/control/IRacecarController.h"

// neural-model 控制器骨架：
// - 目标是承接后续 ghost_graph_v1 的 runtime 接入；
// - 当前版本仅完成模式分流、状态容器和调试快照骨架；
// - 默认 classic 模式完全不受影响。
class NeuralModelController : public IRacecarController
{
public:
    struct Options
    {
        std::string bundle_dir;
        std::string model_path;
        std::string config_path;
        std::string python_executable = "python3";
        std::size_t history_length = 10;
    };

    explicit NeuralModelController(const Options &options);
    ~NeuralModelController() override;

    void Init(const RacecarParams params,
              const RacecarDynamics initialDynamics,
              const RacecarWheel initialWheelState = {}) override;
    void Reset(const RacecarDynamics &initialDynamics,
               const RacecarWheel &initialWheelState = {}) override;
    void SetControlCmd(const ControlCommand &cmd) override;
    void Update(double dt) override;
    const RacecarDebugSnapshot &GetLastStepSnapshot() const override;
    void SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc) override;

private:
    struct BundleSpec
    {
        std::string model_name;
        std::string checkpoint_name;
        std::size_t history_length = 10;
        double sample_dt = 0.02;
        std::vector<std::string> input_features;
        std::vector<std::string> local_target_features;
        std::vector<std::string> pose_target_features;
        std::vector<std::string> ghost_state_order;
        std::vector<std::string> command_order;
        std::string notes;
    };

    struct HistoryEntry
    {
        double command_speed = 0.0;
        double command_angle = 0.0;
        double vx_body = 0.0;
        double vy_body = 0.0;
        double yaw_rate = 0.0;
    };

    void ResolveBundlePaths();
    void LoadBundleSpec();
    void ValidateBundleSpec() const;
    void ResolveRuntimePaths();
    void StartRuntimeProcess();
    void StopRuntimeProcess();
    bool RunPythonInference(const ControlCommand &cmd);
    void ResetGhostStateFromDynamics(const RacecarDynamics &dynamics);
    void PrimeHistory();
    HistoryEntry BuildHistoryEntryFromCurrentState(const ControlCommand &cmd) const;

    Options options_;
    std::filesystem::path bundleDir_;
    std::filesystem::path checkpointPath_;
    std::filesystem::path inferenceSpecPath_;
    std::filesystem::path pythonModuleRoot_;
    std::filesystem::path runtimeScriptPath_;
    std::optional<BundleSpec> bundleSpec_;
    RacecarParams params_;
    RacecarDynamics dynamics_;
    RacecarWheel wheelState_;
    RacecarDebugSnapshot lastStepSnapshot_;

    ControlCommand controlCmd_;
    mutable std::mutex controlCmdMutex_;
    SetPoseFunc setPoseWritebackFunc_;

    bool initialized_{false};
    bool warnedPlaceholder_{false};
    bool bundleReady_{false};
    bool runtimeReady_{false};
    int childPid_{-1};
    FILE *childStdin_{nullptr};
    FILE *childStdout_{nullptr};

    double x_{0.0};
    double y_{0.0};
    double yawUnwrapped_{0.0};
    double vxBody_{0.0};
    double vyBody_{0.0};
    double yawRate_{0.0};

    std::deque<HistoryEntry> history_;
};
