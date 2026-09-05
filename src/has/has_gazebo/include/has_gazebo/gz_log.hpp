#pragma once

#include <gz/common/Console.hh>

// 日志宏双版本统一：Humble(Fortress) 的 gz-common4 只提供 ignerr/ignwarn，
// Jazzy(Harmonic) 的 gz-common6 只提供 gzerr/gzwarn；
// 统一以 ign 前缀为准，插件代码两版本一致。
#ifdef HAS_GAZEBO_JAZZY
#define ignerr gzerr
#define ignwarn gzwarn
#endif
