#pragma once

#include <cstdio>
#include <deque>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "hps_gazebo/racecar/control/VehicleModel.hpp"

// ghost_graph_v1 神经整车模型：
// - 构造时解析 bundle、加载并校验 inference spec、启动持久化 Python 推理 sidecar；
// - Step 维护 (命令, 车体系速度) 历史窗口，经 sidecar 推理得到下一步全局状态；
// - runtime 未就绪时退化为占位模式：保持当前状态不动。
class NeuralModel : public VehicleModel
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

    explicit NeuralModel(const Options &options);
    ~NeuralModel() override;

    void SetParams(const RacecarParams &params) override;
    void Reset(const RacecarDynamics &initialDynamics,
               const RacecarWheel &initialWheelState = {}) override;
    void Step(const ControlCommand &cmd, double dt) override;
    const RacecarDynamics &GetDynamics() const override;
    void FillDebugSnapshot(RacecarDebugSnapshot &snapshot) const override;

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
