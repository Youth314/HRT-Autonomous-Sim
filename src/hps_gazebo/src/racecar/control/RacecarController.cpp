#include "hps_gazebo/racecar/control/RacecarController.h"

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

void RacecarController::Update(double dt, const SetPoseFunc &setPoseFunc)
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

	// 2.1. 执行器模型
	this->executorModel->SetControlCmd(cmdSnapshot);
	this->executorModel->Step(dt);
	this->wheelState = this->executorModel->GetWheelState();

	// 2.2. 轮胎模型
	this->tireModel->SetWheelState(this->wheelState);
	this->tireModel->SetDynamics(this->dynamics);
	this->tireModel->Step(dt);
	this->tireForces = this->tireModel->GetTireForces();

	// 2.3. 动力学模型
	this->dynamicsModel->SetWheelState(this->wheelState);
	this->dynamicsModel->SetDynamics(this->dynamics);
	this->dynamicsModel->SetTireForces(this->tireForces);
	this->dynamicsModel->Step(dt);
	this->dynamics = this->dynamicsModel->GetDynamics();

	// 3. 通知仿真层写回位姿
	if(setPoseFunc)
	{
		setPoseFunc(this->dynamics);
	}

}
