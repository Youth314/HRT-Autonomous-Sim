#pragma once

#include <cstdint>

#include "hps_core/common/MapTypes.hpp"

namespace hps
{
namespace sense_cone_bbox_pub
{

// /sense_cone_bbox 内部状态表中的单个检测记录。
// 复用通用地图记录承载 id/label/pose/size，仅补充检测结果特有的 score。
// 注意：按当前历史约定，发布消息 header 使用 map，但 cone.pose 保持 lidar 坐标。
struct DetectionRecord
{
    common::ConeRecord cone;

    struct DetectionMeta
    {
        double score = 1.0;
    } detection;
};

enum class UpdateType : uint8_t
{
    Upsert = 0,
    Erase = 1,
    ResetAll = 2
};

// 节点内部状态变更工具。
// 在 /sense_cone_bbox 中，UpdateOp 表示当前帧检测表的增删改，而不是增量建图语义。
struct UpdateOp
{
    UpdateType type = UpdateType::Upsert;
    DetectionRecord detection;
    uint32_t id = 0;
};

} // namespace sense_cone_bbox_pub
} // namespace hps
