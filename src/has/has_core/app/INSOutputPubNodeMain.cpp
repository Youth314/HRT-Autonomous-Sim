#include "has_core/topics/INSOutputPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return has::common::RunNode<has::INSOutputPubNode>(argc, argv);
}
