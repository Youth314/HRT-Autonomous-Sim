#pragma once

#include <string>

namespace hps
{

class HpsCore
{
public:
    HpsCore() = default;
    ~HpsCore() = default;

    std::string GetEnviron(const std::string& key) const
    {
        const char* value = std::getenv(key.c_str());
        if (value)
        {
            return std::string(value);
        }
        return std::string();
    }
};

}