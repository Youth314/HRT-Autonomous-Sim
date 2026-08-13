#include "hps_core/topics/RandomizeStartPoseNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::RandomizeStartPoseNode>(argc, argv);
}
