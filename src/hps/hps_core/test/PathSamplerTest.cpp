// PathSampler 黄金向量回放测试。
// 黄金向量由 Python 参考实现生成（src/tools/track/path_sampler.py），
// 规格见 schemas/track_path_spec.md；容差 1e-6 m / 1e-6 rad。

#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "hps_core/common/PathSampler.hpp"

namespace
{

constexpr double kTolerance = 1e-6;

// 从黄金向量的 path JSON 构建 TrackPathSpec（与 TrackProvider::ParsePathSpec 同语义）。
hps::common::TrackPathSpec BuildSpec(const nlohmann::json& path)
{
    hps::common::TrackPathSpec spec;
    std::unordered_map<std::string, size_t> point_index;
    for (const auto& [point_id, item] : path.at("points").items())
    {
        hps::common::Vec3 point;
        point.x = item.at("x").get<double>();
        point.y = item.at("y").get<double>();
        point.z = item.value("z", 0.0);
        point_index[point_id] = spec.points.size();
        spec.points.push_back(point);
    }

    std::string first_start_id;
    std::string last_end_id;
    for (const auto& seg_id_json : path.at("order"))
    {
        const auto& seg = path.at("segments").at(seg_id_json.get<std::string>());
        hps::common::PathSegmentSpec segment;
        const std::string type = seg.at("type").get<std::string>();
        if (type == "line")
        {
            segment.type = hps::common::PathSegmentType::Line;
        }
        else if (type == "arc")
        {
            segment.type = hps::common::PathSegmentType::Arc;
        }
        else
        {
            segment.type = hps::common::PathSegmentType::Bezier;
        }
        for (const auto& pid : seg.at("point_ids"))
        {
            const std::string id = pid.get<std::string>();
            if (first_start_id.empty())
            {
                first_start_id = id;
            }
            last_end_id = id;
            segment.point_indices.push_back(point_index.at(id));
        }
        spec.segments.push_back(std::move(segment));
    }
    spec.closed = (last_end_id == first_start_id);
    return spec;
}

TEST(PathSamplerGolden, MatchesReferenceImplementation)
{
    std::ifstream ifs(PATH_GOLDEN_JSON);
    ASSERT_TRUE(ifs.is_open()) << "golden file not found: " << PATH_GOLDEN_JSON;
    nlohmann::json golden;
    ifs >> golden;

    ASSERT_EQ(golden.at("flatten_samples").get<int>(), hps::common::kPathFlattenSamples)
        << "authoritative flatten density diverged from golden vectors";

    for (const auto& test_case : golden.at("cases"))
    {
        const std::string name = test_case.at("name").get<std::string>();
        SCOPED_TRACE(name);

        const auto spec = BuildSpec(test_case.at("path"));
        const double spacing = test_case.at("spacing").get<double>();
        const auto result = hps::common::SamplePath(spec, spacing);

        const auto& expected = test_case.at("expected");
        EXPECT_EQ(result.closed, expected.at("closed").get<bool>());

        const auto& expected_samples = expected.at("samples");
        ASSERT_EQ(result.points.size(), expected_samples.size());
        for (size_t i = 0; i < result.points.size(); ++i)
        {
            const auto& e = expected_samples[i];
            EXPECT_NEAR(result.points[i].x, e.at("x").get<double>(), kTolerance) << "index " << i;
            EXPECT_NEAR(result.points[i].y, e.at("y").get<double>(), kTolerance) << "index " << i;
            EXPECT_NEAR(result.points[i].z, e.at("z").get<double>(), kTolerance) << "index " << i;
            EXPECT_NEAR(result.points[i].yaw, e.at("yaw").get<double>(), kTolerance) << "index " << i;
            EXPECT_NEAR(result.points[i].s, e.at("s").get<double>(), kTolerance) << "index " << i;
        }
    }
}

// 共线 arc 的退化行为（规格 §2：按直线处理并给出警告）。
TEST(PathSampler, CollinearArcFallsBackToLine)
{
    hps::common::TrackPathSpec spec;
    spec.points = {{0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
    spec.segments.push_back({hps::common::PathSegmentType::Arc, {0, 1, 2}});

    std::vector<std::string> warnings;
    const auto result = hps::common::SamplePath(spec, 2.5, &warnings);

    ASSERT_EQ(warnings.size(), 1u);
    EXPECT_EQ(warnings.front(), "arc-collinear");
    ASSERT_EQ(result.points.size(), 5u);
    EXPECT_NEAR(result.points.back().x, 10.0, kTolerance);
    EXPECT_NEAR(result.points.back().y, 0.0, kTolerance);
}

} // namespace
