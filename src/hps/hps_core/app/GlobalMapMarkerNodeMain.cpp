#include "hps_core/topics/GlobalMapMarkerNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::GlobalMapMarkerNode>(argc, argv);
}
