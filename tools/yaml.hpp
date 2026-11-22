#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <yaml-cpp/yaml.h>

#include "tools/logger.hpp"

namespace tools
{
// Replay configs group parameters by task; flat runtime configs remain supported.
inline YAML::Node load(const std::string & path, const std::string & section = "")
{
  try {
    auto yaml = YAML::LoadFile(path);
    if (!section.empty() && yaml[section]) {
      if (!yaml[section].IsMap()) {
        logger()->error("[YAML] {} must be a map in {}", section, path);
        exit(1);
      }
      return yaml[section];
    }
    return yaml;
  } catch (const YAML::BadFile & e) {
    logger()->error("[YAML] Failed to load file: {}", e.what());
    exit(1);
  } catch (const YAML::ParserException & e) {
    logger()->error("[YAML] Parser error: {}", e.what());
    exit(1);
  }
}

template <typename T>
inline T read(const YAML::Node & yaml, const std::string & key)
{
  if (yaml[key]) return yaml[key].as<T>();
  logger()->error("[YAML] {} not found!", key);
  exit(1);
}

}  // namespace tools

#endif  // TOOLS__YAML_HPP
