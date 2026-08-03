#include "hps_core/topics/SenseConeBBoxMarkerNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::SenseConeBBoxMarkerNode>(argc, argv);
}
