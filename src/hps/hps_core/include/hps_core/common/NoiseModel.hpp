#pragma once

#include <cstdint>
#include <optional>
#include <random>

namespace hps
{
namespace common
{

// 可播种高斯噪声采样器（零 ROS 依赖，供各发布节点复用）：
// - 传入固定 seed 时噪声序列可复现（用于 A/B 对比实验）；
// - 缺省（空 optional）时以 random_device 播种，每次运行不同。
class SeedableGaussian
{
public:
    explicit SeedableGaussian(std::optional<uint32_t> seed = std::nullopt)
        : rng_(seed.has_value() ? std::mt19937(*seed) : std::mt19937(std::random_device{}()))
    {
    }

    // 标准正态分布 N(0, 1) 采样
    double Sample()
    {
        return this->normal01_(this->rng_);
    }

    // 正态分布 N(0, stddev^2) 采样；stddev <= 0 时恒为 0
    double Sample(double stddev)
    {
        if(stddev <= 0.0)
            return 0.0;
        return stddev * this->Sample();
    }

private:
    std::mt19937 rng_; // 随机数引擎
    std::normal_distribution<double> normal01_{0.0, 1.0}; // 标准正态分布
};

// 可播种均匀噪声采样器（与 SeedableGaussian 同风格，用于“最大幅度”语义的有界跳变）。
class SeedableUniform
{
public:
    explicit SeedableUniform(std::optional<uint32_t> seed = std::nullopt)
        : rng_(seed.has_value() ? std::mt19937(*seed) : std::mt19937(std::random_device{}()))
    {
    }

    // 对称均匀采样 U[-half_range, +half_range]；half_range <= 0 时恒为 0
    double SampleSym(double half_range)
    {
        return this->SampleRange(-half_range, half_range);
    }

    // 均匀采样 U[min, max]；max <= min 时恒为 min
    double SampleRange(double min, double max)
    {
        if (max <= min)
        {
            return min;
        }
        return this->uniform01_(this->rng_) * (max - min) + min;
    }

private:
    std::mt19937 rng_; // 随机数引擎
    std::uniform_real_distribution<double> uniform01_{0.0, 1.0}; // 标准均匀分布
};

} // namespace common
} // namespace hps
