#include "hps_gazebo/racecar/control/RacecarController.h"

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

	// 2. 命令延迟线：得到当前生效命令（零阶保持）
	const ControlCommand effectiveCmd = this->ResolveDelayedCommand(cmdSnapshot, dt);

	// 3. 整车模型推进（子步进与否由模型自行决定）
	this->vehicleModel->Step(effectiveCmd, dt);

	// 4. 统一缓存最近一步完整快照，供外部调试模块按需读取。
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
