#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::SenseConeBBoxPubNode>(argc, argv);
}
