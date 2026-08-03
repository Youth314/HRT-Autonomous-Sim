#include "hps_core/topics/LidarOutputMarkerNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::LidarOutputMarkerNode>(argc, argv);
}
