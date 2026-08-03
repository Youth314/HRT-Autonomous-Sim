#include "hps_core/topics/FinalWaypointsSubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::FinalWaypointsSubNode>(argc, argv);
}
