#include "hps_gazebo/racecar/control/NeuralModelController.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <gz/common/Console.hh>
#include <yaml-cpp/yaml.h>

namespace
{

double WrapAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

std::vector<std::string> ReadStringList(const YAML::Node &node, const char *fieldName)
{
    const YAML::Node child = node[fieldName];
    if(!child || !child.IsSequence())
        throw std::runtime_error(std::string("Invalid or missing sequence field: ") + fieldName);

    std::vector<std::string> values;
    values.reserve(child.size());
    for(const auto &item : child)
        values.push_back(item.as<std::string>());
    return values;
}

} // namespace

NeuralModelController::NeuralModelController(const Options &options)
    : options_(options)
{
    if(this->options_.history_length == 0)
        this->options_.history_length = 10;
}

NeuralModelController::~NeuralModelController()
{
    this->StopRuntimeProcess();
}

void NeuralModelController::Init(const RacecarParams params,
                                 const RacecarDynamics initialDynamics,
                                 const RacecarWheel initialWheelState)
{
    this->params_ = params;
    this->ResolveBundlePaths();
    this->LoadBundleSpec();
    this->ValidateBundleSpec();
    this->ResolveRuntimePaths();
    this->StartRuntimeProcess();
    this->Reset(initialDynamics, initialWheelState);
    this->initialized_ = true;
}

void NeuralModelController::Reset(const RacecarDynamics &initialDynamics,
                                  const RacecarWheel &initialWheelState)
{
    this->dynamics_ = initialDynamics;
    this->wheelState_ = initialWheelState;
    this->lastStepSnapshot_ = {};
    this->lastStepSnapshot_.dynamics = this->dynamics_;
    this->lastStepSnapshot_.wheel_state = this->wheelState_;

    {
        std::lock_guard<std::mutex> lock(this->controlCmdMutex_);
        this->controlCmd_ = {};
        this->lastStepSnapshot_.command = this->controlCmd_;
    }

    this->ResetGhostStateFromDynamics(this->dynamics_);
    this->PrimeHistory();
}

void NeuralModelController::SetControlCmd(const ControlCommand &cmd)
{
    std::lock_guard<std::mutex> lock(this->controlCmdMutex_);
    this->controlCmd_ = cmd;
}

void NeuralModelController::Update(double dt)
{
    if(!this->initialized_)
        return;
    if(dt <= 0.0)
        return;

    ControlCommand cmdSnapshot;
    {
        std::lock_guard<std::mutex> lock(this->controlCmdMutex_);
        cmdSnapshot = this->controlCmd_;
    }

    if(!this->warnedPlaceholder_)
    {
        if(this->runtimeReady_)
        {
            ignwarn << "controller_mode=neural-model loaded bundle spec from "
                    << this->inferenceSpecPath_.string()
                    << " and will execute a persistent Python sidecar for inference." << std::endl;
        }
        else
        {
            ignwarn << "controller_mode=neural-model is currently a skeleton only; "
                    << "bundle loading is not ready. The controller will preserve the current "
                    << "dynamics state until runtime integration is implemented." << std::endl;
        }
        this->warnedPlaceholder_ = true;
    }

    const std::size_t historyLength = this->bundleSpec_ ? this->bundleSpec_->history_length : this->options_.history_length;
    this->history_.push_back(this->BuildHistoryEntryFromCurrentState(cmdSnapshot));
    while(this->history_.size() > historyLength)
        this->history_.pop_front();

    if(this->runtimeReady_)
        this->RunPythonInference(cmdSnapshot);

    this->dynamics_.yaw = WrapAngle(this->yawUnwrapped_);
    this->dynamics_.yaw_rate = this->yawRate_;
    this->dynamics_.x = this->x_;
    this->dynamics_.y = this->y_;

    const double c = std::cos(this->dynamics_.yaw);
    const double s = std::sin(this->dynamics_.yaw);
    this->dynamics_.x_vel = c * this->vxBody_ - s * this->vyBody_;
    this->dynamics_.y_vel = s * this->vxBody_ + c * this->vyBody_;

    this->lastStepSnapshot_.dt = dt;
    this->lastStepSnapshot_.command = cmdSnapshot;
    this->lastStepSnapshot_.wheel_state = this->wheelState_;
    this->lastStepSnapshot_.dynamics = this->dynamics_;

    if(this->setPoseWritebackFunc_)
        this->setPoseWritebackFunc_(this->dynamics_);
}

const RacecarDebugSnapshot &NeuralModelController::GetLastStepSnapshot() const
{
    return this->lastStepSnapshot_;
}

void NeuralModelController::SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc)
{
    this->setPoseWritebackFunc_ = setPoseFunc;
}

void NeuralModelController::ResolveBundlePaths()
{
    this->bundleDir_.clear();
    this->checkpointPath_.clear();
    this->inferenceSpecPath_.clear();
    this->bundleReady_ = false;

    if(!this->options_.bundle_dir.empty())
    {
        this->bundleDir_ = std::filesystem::absolute(std::filesystem::path(this->options_.bundle_dir));
        this->checkpointPath_ = this->bundleDir_ / (this->options_.model_path.empty() ? "best.pt" : this->options_.model_path);
        this->inferenceSpecPath_ = this->bundleDir_ / (this->options_.config_path.empty() ? "inference_spec.json" : this->options_.config_path);
        return;
    }

    if(!this->options_.model_path.empty())
        this->checkpointPath_ = std::filesystem::absolute(std::filesystem::path(this->options_.model_path));
    if(!this->options_.config_path.empty())
        this->inferenceSpecPath_ = std::filesystem::absolute(std::filesystem::path(this->options_.config_path));
}

void NeuralModelController::LoadBundleSpec()
{
    if(this->checkpointPath_.empty())
        throw std::runtime_error("neural-model requires a checkpoint path or bundle directory.");
    if(this->inferenceSpecPath_.empty())
        throw std::runtime_error("neural-model requires an inference_spec.json path or bundle directory.");
    if(!std::filesystem::exists(this->checkpointPath_))
        throw std::runtime_error("Neural-model checkpoint does not exist: " + this->checkpointPath_.string());
    if(!std::filesystem::exists(this->inferenceSpecPath_))
        throw std::runtime_error("Neural-model inference spec does not exist: " + this->inferenceSpecPath_.string());

    const YAML::Node specNode = YAML::LoadFile(this->inferenceSpecPath_.string());

    BundleSpec spec;
    spec.model_name = specNode["model_name"].as<std::string>();
    spec.checkpoint_name = specNode["checkpoint_name"].as<std::string>();
    spec.history_length = specNode["history_length"].as<std::size_t>();
    spec.sample_dt = specNode["sample_dt"].as<double>();
    spec.input_features = ReadStringList(specNode, "input_features");
    spec.local_target_features = ReadStringList(specNode, "local_target_features");
    spec.pose_target_features = ReadStringList(specNode, "pose_target_features");
    spec.ghost_state_order = ReadStringList(specNode, "ghost_state_order");
    spec.command_order = ReadStringList(specNode, "command_order");
    if(specNode["notes"])
        spec.notes = specNode["notes"].as<std::string>();

    this->bundleSpec_ = std::move(spec);
    this->bundleReady_ = true;
}

void NeuralModelController::ValidateBundleSpec() const
{
    if(!this->bundleSpec_)
        throw std::runtime_error("Bundle spec was not loaded before validation.");

    const BundleSpec &spec = *this->bundleSpec_;
    if(spec.model_name != "ghost_graph_v1")
        throw std::runtime_error("Unsupported neural-model bundle model_name: " + spec.model_name);

    const std::vector<std::string> expectedInputFeatures = {
        "command_speed", "command_angle", "vx_body", "vy_body", "yaw_rate"};
    if(spec.input_features != expectedInputFeatures)
        throw std::runtime_error("neural-model bundle input_features do not match ghost_graph_v1 runtime expectation.");

    const std::vector<std::string> expectedGhostStateOrder = {
        "x", "y", "yaw_unwrapped", "vx", "vy", "yaw_rate"};
    if(spec.ghost_state_order != expectedGhostStateOrder)
        throw std::runtime_error("neural-model bundle ghost_state_order does not match runtime expectation.");

    const std::vector<std::string> expectedCommandOrder = {"speed", "angle"};
    if(spec.command_order != expectedCommandOrder)
        throw std::runtime_error("neural-model bundle command_order does not match runtime expectation.");

    if(this->options_.history_length != spec.history_length)
    {
        ignwarn << "neural-model history_length option (" << this->options_.history_length
                << ") does not match bundle spec (" << spec.history_length
                << "). Runtime buffer length will follow the bundle spec." << std::endl;
    }
}

void NeuralModelController::ResolveRuntimePaths()
{
    this->runtimeReady_ = false;
    this->pythonModuleRoot_.clear();
    this->runtimeScriptPath_.clear();

    if(this->bundleDir_.empty())
        return;

    const std::filesystem::path neuralRoot = this->bundleDir_.parent_path().parent_path().parent_path();
    this->pythonModuleRoot_ = neuralRoot / "src";
    this->runtimeScriptPath_ = this->pythonModuleRoot_ / "neural_dynamics" / "runtime" / "bridge_stdio.py";
    this->runtimeReady_ = std::filesystem::exists(this->runtimeScriptPath_);
    if(!this->runtimeReady_)
    {
        ignwarn << "neural-model runtime script not found at " << this->runtimeScriptPath_.string()
                << ". Controller will stay in placeholder mode." << std::endl;
    }
}

void NeuralModelController::StartRuntimeProcess()
{
    if(!this->runtimeReady_)
        return;
    if(this->childPid_ > 0)
        return;

    int stdinPipe[2]{-1, -1};
    int stdoutPipe[2]{-1, -1};
    if(pipe(stdinPipe) != 0 || pipe(stdoutPipe) != 0)
    {
        ignwarn << "Failed to create pipes for neural-model runtime sidecar." << std::endl;
        this->runtimeReady_ = false;
        return;
    }

    const pid_t pid = fork();
    if(pid < 0)
    {
        ignwarn << "fork() failed for neural-model runtime sidecar." << std::endl;
        close(stdinPipe[0]);
        close(stdinPipe[1]);
        close(stdoutPipe[0]);
        close(stdoutPipe[1]);
        this->runtimeReady_ = false;
        return;
    }

    if(pid == 0)
    {
        close(stdinPipe[1]);
        close(stdoutPipe[0]);
        dup2(stdinPipe[0], STDIN_FILENO);
        dup2(stdoutPipe[1], STDOUT_FILENO);
        close(stdinPipe[0]);
        close(stdoutPipe[1]);
        setenv("PYTHONPATH", this->pythonModuleRoot_.string().c_str(), 1);
        execl(
            this->options_.python_executable.c_str(),
            this->options_.python_executable.c_str(),
            this->runtimeScriptPath_.string().c_str(),
            "--bundle-dir",
            this->bundleDir_.string().c_str(),
            static_cast<char *>(nullptr));
        _exit(127);
    }

    close(stdinPipe[0]);
    close(stdoutPipe[1]);
    this->childPid_ = static_cast<int>(pid);
    this->childStdin_ = fdopen(stdinPipe[1], "w");
    this->childStdout_ = fdopen(stdoutPipe[0], "r");
    if(this->childStdin_ == nullptr || this->childStdout_ == nullptr)
    {
        ignwarn << "fdopen() failed for neural-model runtime sidecar." << std::endl;
        this->StopRuntimeProcess();
        this->runtimeReady_ = false;
        return;
    }

    char *readyLine = nullptr;
    size_t readyCap = 0;
    const ssize_t readyLen = getline(&readyLine, &readyCap, this->childStdout_);
    const std::string ready = (readyLen > 0) ? std::string(readyLine, static_cast<std::size_t>(readyLen)) : "";
    free(readyLine);
    if(ready.rfind("READY", 0) != 0)
    {
        ignwarn << "neural-model runtime sidecar failed to become ready. First line: " << ready << std::endl;
        this->StopRuntimeProcess();
        this->runtimeReady_ = false;
    }
}

void NeuralModelController::StopRuntimeProcess()
{
    if(this->childStdin_ != nullptr)
    {
        std::fputs("QUIT\n", this->childStdin_);
        std::fflush(this->childStdin_);
        std::fclose(this->childStdin_);
        this->childStdin_ = nullptr;
    }
    if(this->childStdout_ != nullptr)
    {
        std::fclose(this->childStdout_);
        this->childStdout_ = nullptr;
    }
    if(this->childPid_ > 0)
    {
        int status = 0;
        waitpid(this->childPid_, &status, 0);
        this->childPid_ = -1;
    }
}

bool NeuralModelController::RunPythonInference(const ControlCommand &cmd)
{
    if(!this->runtimeReady_ || this->childStdin_ == nullptr || this->childStdout_ == nullptr)
        return false;

    std::ostringstream historyStream;
    historyStream << std::fixed << std::setprecision(9);
    bool first = true;
    for(const HistoryEntry &entry : this->history_)
    {
        const double values[5] = {
            entry.command_speed,
            entry.command_angle,
            entry.vx_body,
            entry.vy_body,
            entry.yaw_rate,
        };
        for(double value : values)
        {
            if(!first)
                historyStream << ",";
            historyStream << value;
            first = false;
        }
    }

    std::ostringstream globalStream;
    globalStream << std::fixed << std::setprecision(9)
                 << this->x_ << "," << this->y_ << "," << this->yawUnwrapped_;

    const std::string request =
        std::string("{\"history\":\"") + historyStream.str() +
        "\",\"current_global\":\"" + globalStream.str() + "\"}\n";
    if(std::fputs(request.c_str(), this->childStdin_) == EOF || std::fflush(this->childStdin_) != 0)
    {
        ignwarn << "Failed to write request to neural-model runtime sidecar." << std::endl;
        return false;
    }

    char *line = nullptr;
    size_t cap = 0;
    const ssize_t len = getline(&line, &cap, this->childStdout_);
    if(len <= 0)
    {
        free(line);
        ignwarn << "Failed to read response from neural-model runtime sidecar." << std::endl;
        return false;
    }
    std::string output(line, static_cast<std::size_t>(len));
    free(line);
    if(output.rfind("ERROR ", 0) == 0)
    {
        ignwarn << "neural-model runtime sidecar returned error: " << output << std::endl;
        return false;
    }

    std::istringstream parsed(output);
    double xNext = 0.0;
    double yNext = 0.0;
    double yawUnwrappedNext = 0.0;
    double vxNext = 0.0;
    double vyNext = 0.0;
    double yawRateNext = 0.0;
    if(!(parsed >> xNext >> yNext >> yawUnwrappedNext >> vxNext >> vyNext >> yawRateNext))
    {
        ignwarn << "Failed to parse neural-model runtime output: " << output << std::endl;
        return false;
    }

    this->x_ = xNext;
    this->y_ = yNext;
    this->yawUnwrapped_ = yawUnwrappedNext;
    this->vxBody_ = vxNext;
    this->vyBody_ = vyNext;
    this->yawRate_ = yawRateNext;
    (void)cmd;
    return true;
}

void NeuralModelController::ResetGhostStateFromDynamics(const RacecarDynamics &dynamics)
{
    this->x_ = dynamics.x;
    this->y_ = dynamics.y;
    this->yawUnwrapped_ = dynamics.yaw;
    this->yawRate_ = dynamics.yaw_rate;

    const double c = std::cos(dynamics.yaw);
    const double s = std::sin(dynamics.yaw);
    this->vxBody_ = c * dynamics.x_vel + s * dynamics.y_vel;
    this->vyBody_ = -s * dynamics.x_vel + c * dynamics.y_vel;
}

void NeuralModelController::PrimeHistory()
{
    this->history_.clear();
    const HistoryEntry entry = this->BuildHistoryEntryFromCurrentState({});
    const std::size_t historyLength = this->bundleSpec_ ? this->bundleSpec_->history_length : this->options_.history_length;
    for(std::size_t idx = 0; idx < historyLength; ++idx)
        this->history_.push_back(entry);
}

NeuralModelController::HistoryEntry NeuralModelController::BuildHistoryEntryFromCurrentState(
    const ControlCommand &cmd) const
{
    HistoryEntry entry;
    entry.command_speed = cmd.linear_velocity;
    entry.command_angle = cmd.steering_angle;
    entry.vx_body = this->vxBody_;
    entry.vy_body = this->vyBody_;
    entry.yaw_rate = this->yawRate_;
    return entry;
}
