#include "has_gazebo/racecar/control/RacecarController.h"

void RacecarController::Init(const RacecarParams params,
                             const RacecarDynamics initialDynamics,
                             const RacecarWheel initialWheelState)
{
	this->params = params;
	if(this->vehicleModel)
		this->vehicleModel->SetParams(this->params);

	this->Reset(initialDynamics, initialWheelState);
	this->initialized = true;
}

void RacecarController::Reset(const RacecarDynamics &initialDynamics,
							  const RacecarWheel &initialWheelState)
{
	this->initialDynamics = initialDynamics;
	this->initialWheelState = initialWheelState;

	{
		// 复位语义：清除制动模式，回到正常驾驶（与"复位清空命令"一致）
		std::lock_guard<std::mutex> lock(this->brakeMutex);
		this->controlMode = ControlMode::kDrive;
		this->brakeDecel = 0.0;
		this->lastDriveSteer = 0.0;
	}

	ControlCommand resetCmd;
	{
		std::lock_guard<std::mutex> lock(this->controlCmdMutex);
		this->controlCmd = {};
		resetCmd = this->controlCmd;
	}
	this->ResetCommandDelayLine();

	if(this->vehicleModel)
		this->vehicleModel->Reset(initialDynamics, initialWheelState);

	this->lastStepSnapshot = {};
	this->lastStepSnapshot.command = resetCmd;
	this->lastStepSnapshot.wheel_state = initialWheelState;
	this->lastStepSnapshot.dynamics = initialDynamics;
}

void RacecarController::SetControlCmd(const ControlCommand &cmd)
{
	std::lock_guard<std::mutex> lock(this->controlCmdMutex);
	this->controlCmd = cmd;
}

void RacecarController::Brake(double decel)
{
	std::lock_guard<std::mutex> lock(this->brakeMutex);
	this->controlMode = ControlMode::kBrake;
	this->brakeDecel = std::max(0.0, decel);
	// 转向保持：制动期间沿用当前驾驶命令的转角（零阶保持）。
	// 为避免跨互斥（brakeMutex -> controlCmdMutex）引入锁序问题，这里只在此刻
	// 记录一次；Update 仲裁在 kDrive 分支持续刷新 lastDriveSteer。
	std::lock_guard<std::mutex> cmdLock(this->controlCmdMutex);
	this->lastDriveSteer = this->controlCmd.steering_angle;
}

void RacecarController::ReleaseBrake()
{
	std::lock_guard<std::mutex> lock(this->brakeMutex);
	this->controlMode = ControlMode::kDrive;
	this->brakeDecel = 0.0;
}

const RacecarDebugSnapshot &RacecarController::GetLastStepSnapshot() const
{
	return this->lastStepSnapshot;
}

void RacecarController::SetVehicleModel(std::unique_ptr<VehicleModel> model)
{
	this->vehicleModel = std::move(model);
	if(this->vehicleModel)
	{
		// 将当前参数和状态同步给新模型
		this->vehicleModel->SetParams(this->params);
		this->vehicleModel->Reset(this->initialDynamics, this->initialWheelState);
	}
}

void RacecarController::SetCommandDelay(double delay)
{
	this->commandDelay = delay > 0.0 ? delay : 0.0;
}

void RacecarController::SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc)
{
	this->setPoseWritebackFunc = setPoseFunc;
}

void RacecarController::Update(double dt)
{
	if(!this->vehicleModel)
		return;
	if(!this->initialized)
		return;
	if(dt <= 0.0)
		return;

	// 1. 取控制命令快照（线程安全）
	ControlCommand cmdSnapshot;
	{
		std::lock_guard<std::mutex> lock(this->controlCmdMutex);
		cmdSnapshot = this->controlCmd;
	}

	// 2. 控制模式仲裁：根据当前模式决定下发哪种动力学请求。
	//    - kDrive：驾驶命令经命令延迟线生效（现有路径）；
	//    - kBrake：生成制动命令（目标速度 0 + 制动减速度 + 转向保持），
	//      独立于驾驶命令链，不过延迟线（紧急制动通道语义）。
	ControlCommand effectiveCmd;
	{
		std::lock_guard<std::mutex> lock(this->brakeMutex);
		if(this->controlMode == ControlMode::kBrake)
		{
			effectiveCmd = ControlCommand{};
			effectiveCmd.mode = CommandMode::kBrake;
			effectiveCmd.brake_deceleration = this->brakeDecel;
			effectiveCmd.steering_angle = this->lastDriveSteer;
		}
		else
		{
			effectiveCmd = this->ResolveDelayedCommand(cmdSnapshot, dt);
			this->lastDriveSteer = effectiveCmd.steering_angle;
		}
	}

	// 3. 整车模型推进（子步进与否由模型自行决定）
	this->vehicleModel->Step(effectiveCmd, dt);

	// 4. 统一缓存最近一步完整快照，供外部调试模块按需读取。
	//    注意：command 记的是原始驾驶命令快照（制动模式下模型实际收到的是
	//    仲裁生成的制动命令，未在此体现）。
	this->lastStepSnapshot.dt = dt;
	this->lastStepSnapshot.command = cmdSnapshot;
	this->vehicleModel->FillDebugSnapshot(this->lastStepSnapshot);
	this->lastStepSnapshot.dynamics = this->vehicleModel->GetDynamics();

	// 5. 通知仿真层写回位姿
	if(this->setPoseWritebackFunc)
	{
		this->setPoseWritebackFunc(this->vehicleModel->GetDynamics());
	}
}

ControlCommand RacecarController::ResolveDelayedCommand(const ControlCommand &rawCmd, double dt)
{
	// 快速路径：无延迟时直接透传原始命令
	if(this->commandDelay <= 0.0)
		return rawCmd;

	this->commandSimTime += dt;

	// 仅在命令变化时记录变化点（值比较：命令仅两个 double，拷贝无浮点误差）
	if(rawCmd.linear_velocity != this->lastPushedCmd.linear_velocity ||
	   rawCmd.steering_angle != this->lastPushedCmd.steering_angle)
	{
		this->commandHistory.emplace_back(this->commandSimTime, rawCmd);
		this->lastPushedCmd = rawCmd;
	}

	// 取 commandSimTime - commandDelay 时刻生效的命令（零阶保持）：
	// 弹出已过期的变化点，使队首即为目标时刻正在生效的命令
	const double targetTime = this->commandSimTime - this->commandDelay;
	while(this->commandHistory.size() >= 2 && this->commandHistory[1].first <= targetTime)
		this->commandHistory.pop_front();

	return this->commandHistory.front().second;
}

void RacecarController::ResetCommandDelayLine()
{
	this->commandSimTime = 0.0;
	this->commandHistory.clear();
	this->commandHistory.emplace_back(0.0, ControlCommand{});
	this->lastPushedCmd = ControlCommand{};
}
