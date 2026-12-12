#pragma once

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <stdexcept>
#include <string>

namespace rm_utils
{

// 只为缺席的可选字段使用默认值。显式 null、容器和转换失败均报告文件及字段。
template <class ValueType>
[[nodiscard]] ValueType yaml_field(const YAML::Node &map, const char *key, const ValueType &fallback,
                                   const std::filesystem::path &path, const char *section)
{
    if (!map.IsDefined())
        return fallback;
    if (!map.IsMap())
        throw std::runtime_error(path.string() + ": " + section + " must be a map");

    const auto node = map[key];
    if (!node.IsDefined())
        return fallback;
    if (!node.IsScalar())
        throw std::runtime_error(path.string() + ": " + section + "." + key + " must be a scalar");
    try
    {
        return node.as<ValueType>();
    }
    catch (const YAML::Exception &error)
    {
        throw std::runtime_error(path.string() + ": " + section + "." + key + ": " + error.what());
    }
}

} // namespace rm_utils
