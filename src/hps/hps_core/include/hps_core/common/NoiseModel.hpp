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

// 可播种一阶自回归（AR(1)）有色噪声采样器（0 ROS 依赖，与 SeedableGaussian 同风格）：
// - 每步递推 x_k = phi * x_{k-1} + sigma_w * eps_k（eps ~ N(0,1)）；
// - phi = 0 时退化为白噪声；|phi| 应 < 1（稳态方差 sigma_x = sigma_w / sqrt(1 - phi^2)）；
// - 相关时间 tau 与步长 dt 的换算由调用方完成：phi = exp(-dt / tau)，
//   实车 /INSOutput 噪声为有色（RTK/组合导航滤波输出），AR(1) 是其最小实现；
// - Configure() 不重置状态：允许运行中按工况切换 sigma_w（如速度分档噪声）。
class SeedableAR1
{
public:
    explicit SeedableAR1(std::optional<uint32_t> seed = std::nullopt)
        : rng_(seed.has_value() ? std::mt19937(*seed) : std::mt19937(std::random_device{}()))
    {
    }

    // 配置 AR(1) 参数；phi 自动夹取 [0, 1)；sigma_w <= 0 时输出恒 0
    void Configure(double phi, double sigma_w)
    {
        phi_ = (phi > 0.0 && phi < 1.0) ? phi : 0.0;
        sigma_w_ = sigma_w;
    }

    // 每步采样（通常每发布周期调用一次），返回本帧噪声值
    double Sample()
    {
        if(sigma_w_ <= 0.0)
        {
            x_ = 0.0;
            return 0.0;
        }
        const double eps = this->normal01_(this->rng_);
        x_ = phi_ * x_ + sigma_w_ * eps;
        return x_;
    }

    // 重置噪声状态（如车辆 RESET 后）
    void Reset()
    {
        x_ = 0.0;
    }

private:
    std::mt19937 rng_; // 随机数引擎
    std::normal_distribution<double> normal01_{0.0, 1.0}; // 标准正态分布
    double phi_ = 0.0;   // 一阶自回归系数（0 = 白噪声）
    double sigma_w_ = 0.0; // 每帧新息标准差
    double x_ = 0.0;      // 上一帧噪声值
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
