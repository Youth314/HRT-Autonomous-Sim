#include "has_core/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return has::common::RunNode<has::SenseConeBBoxPubNode>(argc, argv);
}
