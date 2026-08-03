#include "hps_core/topics/lidar_output_pub/LidarOutputPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::LidarOutputPubNode>(argc, argv);
}
