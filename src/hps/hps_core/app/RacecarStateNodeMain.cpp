#include "hps_core/racecar/RacecarStateNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::RacecarStateNode>(argc, argv);
}
