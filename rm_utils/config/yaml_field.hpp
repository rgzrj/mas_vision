#pragma once

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>

namespace rm_utils
{

// 仅字段缺席时返回空值，默认值由所属模块决定。显式 null、容器和转换失败均报告文件及字段。
template <class ValueType>
[[nodiscard]] std::optional<ValueType> yaml_field(const YAML::Node &map, const char *key,
                                                  const std::filesystem::path &path, const char *section)
{
    if (!map.IsDefined())
        return std::nullopt;
    if (!map.IsMap())
        throw std::runtime_error(path.string() + ": " + section + " must be a map");

    const auto node = map[key];
    if (!node.IsDefined())
        return std::nullopt;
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
