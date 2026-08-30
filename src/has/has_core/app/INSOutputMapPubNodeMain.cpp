#include "has_core/topics/INSOutputMapPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char* argv[])
{
    return has::common::RunNode<has::INSOutputMapPubNode>(argc, argv);
}
