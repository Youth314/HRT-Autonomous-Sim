#include "has_core/topics/lidar_output_pub/LidarOutputPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return has::common::RunNode<has::LidarOutputPubNode>(argc, argv);
}
