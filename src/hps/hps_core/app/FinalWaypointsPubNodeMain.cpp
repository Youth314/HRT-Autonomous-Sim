#include "hps_core/topics/FinalWaypointsPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::FinalWaypointsPubNode>(argc, argv);
}
