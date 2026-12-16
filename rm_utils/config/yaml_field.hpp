#pragma once

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>

namespace rm_utils
{

/**
 * @brief 从已加载的配置段读取一个可选标量，默认值和取值范围由调用方决定。
 * @note 本项目仅用于 DisplayConfig、record::RecorderConfig 及 record/replay 应用的可选配置读取。
 *       算法与硬件模块的必填参数直接使用 YAML::Node::as<T>()。
 * @param map 已定位的配置段，例如根节点下的 display。
 * @param key 当前段内的字段名，不展开点分路径。
 * @param path 配置文件路径。
 * @param section 配置段名称，与 path 一起用于生成错误信息。
 * @return 配置段或字段缺失时返回 std::nullopt，否则返回转换后的值。
 * @throws std::runtime_error 配置段类型错误，或字段为 null、容器或无法转换的标量。
 */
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
