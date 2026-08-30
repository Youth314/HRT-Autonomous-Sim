#include "has_core/topics/FinalWaypointsPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return has::common::RunNode<has::FinalWaypointsPubNode>(argc, argv);
}
