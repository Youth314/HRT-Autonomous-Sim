#include "hps_gazebo/racecar/control/RacecarController.h"

#include <algorithm>
#include <cmath>

void RacecarController::Init(const RacecarParams params,
                             const RacecarDynamics initialDynamics,
                             const RacecarWheel initialWheelState)
{
	this->params = params;
	this->Reset(initialDynamics, initialWheelState);
	this->initialized = true;
}

void RacecarController::Reset(const RacecarDynamics &initialDynamics,
							  const RacecarWheel &initialWheelState)
{
	this->dynamics = initialDynamics;
	this->wheelState = initialWheelState;
	this->tireForces = {};
	this->lastStepSnapshot = {};
	this->lastStepSnapshot.dynamics = this->dynamics;
	this->lastStepSnapshot.wheel_state = this->wheelState;
	this->lastStepSnapshot.tire_forces = this->tireForces;

	ControlCommand resetCmd;
	{
		std::lock_guard<std::mutex> lock(this->controlCmdMutex);
		this->controlCmd = {};
		resetCmd = this->controlCmd;
		this->lastStepSnapshot.command = resetCmd;
	}

	if(this->executorModel)
	{
		this->executorModel->SetControlCmd(resetCmd);
		this->executorModel->SetWheelState(this->wheelState);
		this->executorModel->ResetCommandDelay();
	}
	if(this->tireModel)
	{
		this->tireModel->SetWheelState(this->wheelState);
		this->tireModel->SetDynamics(this->dynamics);
	}
	if(this->dynamicsModel)
	{
		this->dynamicsModel->SetWheelState(this->wheelState);
		this->dynamicsModel->SetTireForces(this->tireForces);
		this->dynamicsModel->SetDynamics(this->dynamics);
	}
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

void RacecarController::SetExecutorModel(std::unique_ptr<ExecutorModel> model)
{
	this->executorModel = std::move(model);
	if(this->executorModel)
	{
		ControlCommand cmdSnapshot;
		{
			std::lock_guard<std::mutex> lock(this->controlCmdMutex);
			cmdSnapshot = this->controlCmd;
		}

		// 将当前参数和状态同步给新模型
		this->executorModel->SetParams(this->params);
		this->executorModel->SetControlCmd(cmdSnapshot);
		this->executorModel->SetWheelState(this->wheelState);
		this->executorModel->SetCommandDelay(this->commandDelay);
	}
}

void RacecarController::SetTireModel(std::unique_ptr<TireModel> model)
{
	this->tireModel = std::move(model);
	if(this->tireModel)
	{
		// 将当前参数和状态同步给新模型
		this->tireModel->SetParams(this->params);
		this->tireModel->SetWheelState(this->wheelState);
		this->tireModel->SetDynamics(this->dynamics);
	}
}

void RacecarController::SetDynamicsModel(std::unique_ptr<DynamicsModel> model)
{
	this->dynamicsModel = std::move(model);
	if(this->dynamicsModel)
	{
		// 将当前参数和状态同步给新模型
		this->dynamicsModel->SetParams(this->params);
		this->dynamicsModel->SetDynamics(this->dynamics);
		this->dynamicsModel->SetWheelState(this->wheelState);
	}
}

void RacecarController::SetCommandDelay(double delay)
{
	this->commandDelay = delay;
	if(this->executorModel)
	{
		this->executorModel->SetCommandDelay(this->commandDelay);
	}
}

void RacecarController::SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc)
{
	this->setPoseWritebackFunc = setPoseFunc;
}

void RacecarController::SetDynamicsRuntimeCallbacks(
	const DynamicsModel::ApplyWrenchFunc &applyWrenchFunc,
	const DynamicsModel::ReadDynamicsStateFunc &readStateFunc)
{
	if(!this->dynamicsModel)
		return;

	this->dynamicsModel->SetApplyWrenchFunc(applyWrenchFunc);
	this->dynamicsModel->SetReadDynamicsStateFunc(readStateFunc);
}

void RacecarController::Update(double dt)
{
	if(!this->executorModel)
		return;
	if(!this->tireModel)
		return;
	if(!this->dynamicsModel)
		return;
	if(!this->initialized)
		return;

	// 1. 取控制命令快照（线程安全）
	ControlCommand cmdSnapshot;
	{
		std::lock_guard<std::mutex> lock(this->controlCmdMutex);
		cmdSnapshot = this->controlCmd;
	}

	// 将外部 dt 分解为不超过 1ms 的内部子步，保证显式积分稳定性
	const double maxSubStep = 0.001;
	const int nSteps = std::max(1, static_cast<int>(std::ceil(dt / maxSubStep)));
	const double subDt = dt / static_cast<double>(nSteps);

	for (int i = 0; i < nSteps; i++)
	{
		// 2.1. 执行器模型（固定命令，子步进细化延迟线/速率限幅）
		this->executorModel->SetControlCmd(cmdSnapshot);
		this->executorModel->Step(subDt);
		this->wheelState = this->executorModel->GetWheelState();

		// 2.2. 轮胎模型
		this->tireModel->SetWheelState(this->wheelState);
		this->tireModel->SetDynamics(this->dynamics);
		this->tireModel->Step(subDt);
		this->tireForces = this->tireModel->GetTireForces();

		// 2.3. 动力学模型
		this->dynamicsModel->SetWheelState(this->wheelState);
		this->dynamicsModel->SetDynamics(this->dynamics);
		this->dynamicsModel->SetTireForces(this->tireForces);
		this->dynamicsModel->Step(subDt);
		this->dynamics = this->dynamicsModel->GetDynamics();
	}

	// 统一缓存最近一步完整快照，供外部调试模块按需读取。
	this->lastStepSnapshot.dt = dt;
	this->lastStepSnapshot.command = cmdSnapshot;
	this->lastStepSnapshot.wheel_state = this->wheelState;
	this->lastStepSnapshot.tire_forces = this->tireForces;
	this->lastStepSnapshot.dynamics = this->dynamics;

	// 3. 通知仿真层写回位姿
	if(this->setPoseWritebackFunc)
	{
		this->setPoseWritebackFunc(this->dynamics);
	}
}
