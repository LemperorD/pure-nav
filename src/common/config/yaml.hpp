#pragma once
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace pure::common::config {
inline void uniqueKeys(const YAML::Node& node, const std::string& context) {
  if (node.IsMap()) {
    std::set<std::string> names;
    for (const auto& item : node) {
      const auto key = item.first.as<std::string>();
      if (!names.insert(key).second) throw std::invalid_argument(context + ": duplicate key " + key);
      uniqueKeys(item.second, context + "." + key);
    }
  } else if (node.IsSequence()) {
    for (std::size_t i = 0; i < node.size(); ++i) uniqueKeys(node[i], context + "[" + std::to_string(i) + "]");
  }
}

namespace detail {
inline YAML::Node merge(YAML::Node base, const YAML::Node& overlay) {
  if (!base.IsMap() || !overlay.IsMap()) return overlay;
  const YAML::Node& const_base = base;
  for (const auto& item : overlay) {
    const auto key = item.first.as<std::string>();
    const YAML::Node existing = const_base[key];
    if (existing.IsMap() && item.second.IsMap()) {
      base[key] = merge(existing, item.second);
    } else {
      base[key] = item.second;
    }
  }
  return base;
}

inline YAML::Node loadFile(const std::filesystem::path& path,
                           std::set<std::filesystem::path>& active) {
  const auto absolute = std::filesystem::absolute(path).lexically_normal();
  if (!active.insert(absolute).second) {
    throw std::invalid_argument("config extends cycle: " + path.string());
  }
  try {
    YAML::Node root;
    try {
      root = YAML::LoadFile(absolute.string());
    } catch (const YAML::Exception& e) {
      throw std::invalid_argument(path.string() + ": " + e.what());
    }
    if (!root.IsMap()) throw std::invalid_argument("root must be a mapping");
    uniqueKeys(root, path.string());
    if (root["extends"]) {
      if (!root["extends"].IsScalar()) {
        throw std::invalid_argument(path.string() + ": extends must name a file");
      }
      const auto name = root["extends"].as<std::string>();
      if (name.empty()) {
        throw std::invalid_argument(path.string() + ": extends must name a file");
      }
      const auto base = (absolute.parent_path() / name).lexically_normal();
      if (base.parent_path() != absolute.parent_path()) {
        throw std::invalid_argument(
            path.string() + ": extends must reference a file in the same directory");
      }
      root.remove("extends");
      root = merge(loadFile(base, active), root);
      uniqueKeys(root, path.string());
    }
    active.erase(absolute);
    return root;
  } catch (...) {
    active.erase(absolute);
    throw;
  }
}
}  // namespace detail

inline YAML::Node load(const std::filesystem::path& path) {
  std::set<std::filesystem::path> active;
  return detail::loadFile(path, active);
}
inline void keys(const YAML::Node& node, std::initializer_list<const char*> allowed,
                 const std::string& context) {
  if (!node.IsMap()) throw std::invalid_argument(context + " must be a mapping");
  std::set<std::string> names, valid;
  for (const char* name : allowed) valid.insert(name);
  for (const auto& item : node) {
    const auto name = item.first.as<std::string>();
    if (!names.insert(name).second) throw std::invalid_argument(context + ": duplicate key " + name);
    if (!valid.count(name)) throw std::invalid_argument(context + ": unknown key " + name);
  }
}
template<class T> T value(const YAML::Node& node, const char* name) {
  if (!node[name] || !node[name].IsScalar()) throw std::invalid_argument(std::string("missing scalar: ") + name);
  return node[name].as<T>();
}
inline double number(const YAML::Node& node, const char* name, bool allow_zero = false) {
  const double v = value<double>(node, name);
  if (!std::isfinite(v) || v < 0 || (!allow_zero && v == 0))
    throw std::invalid_argument(std::string(name) + " must be finite and " + (allow_zero ? "nonnegative" : "positive"));
  return v;
}
inline std::size_t count(const YAML::Node& node, const char* name) {
  const auto v = value<long long>(node, name);
  if (v < 1 || static_cast<unsigned long long>(v) > std::numeric_limits<std::size_t>::max())
    throw std::invalid_argument(std::string(name) + " must be a positive integer");
  return static_cast<std::size_t>(v);
}
// Schema version is optional for the editable process files; an explicit version
// must still be supported. Algorithm loaders can require it with value<int>().
inline void version(const YAML::Node& root) {
  if (root["version"] && value<int>(root, "version") != 1)
    throw std::invalid_argument("unsupported config version");
}
inline std::filesystem::path resolve(const std::filesystem::path& file, const std::string& name) {
  if (name.empty()) return {};
  return (std::filesystem::absolute(file).parent_path() / name).lexically_normal();
}
inline std::filesystem::path moduleFile(const std::filesystem::path& directory,
                                       const std::string& filename = "config.yaml") {
  const auto path = (directory / filename).lexically_normal();
  if (!path.is_absolute() || !std::filesystem::is_regular_file(path))
    throw std::invalid_argument("module config unavailable: " + path.string());
  return path;
}
} // namespace pure::common::config
