#include "hps_core/topics/PlanningSimulatorNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::PlanningSimulatorNode>(argc, argv);
}
