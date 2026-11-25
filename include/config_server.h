//
// Created by root on 2026/11/24.
//

#ifndef DX_PCD_PREPROCESS_CONFIG_SERVER_H
#define DX_PCD_PREPROCESS_CONFIG_SERVER_H

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>


class ConfigServer
{
public:
  ConfigServer() = default;

  explicit ConfigServer(const std::string& config_file)
  {
    load(config_file);
  }

  void load(const std::string& config_file)
  {
    std::ifstream file(config_file);
    if (!file.is_open())
    {
      throw std::runtime_error("Cannot open config file: " + config_file);
    }
    data_ = nlohmann::json::parse(file, nullptr, true);
  }

  bool has(const std::string& key) const
  {
    return find(key) != nullptr;
  }

  template <typename T>
  T get(const std::string& key, const T& default_value) const
  {
    const nlohmann::json* node = find(key);
    if (node == nullptr || node->is_null())
    {
      return default_value;
    }
    return node->get<T>();
  }

  std::string get(const std::string& key, const char* default_value) const
  {
    return get<std::string>(key, std::string(default_value));
  }

  template <typename T>
  T require(const std::string& key) const
  {
    const nlohmann::json* node = find(key);
    if (node == nullptr)
    {
      throw std::runtime_error("Missing required config key: " + key);
    }
    return node->get<T>();
  }

  const nlohmann::json& raw() const
  {
    return data_;
  }

private:
  const nlohmann::json* find(const std::string& key) const
  {
    const nlohmann::json* node = &data_;

    std::string path = key;
    std::replace(path.begin(), path.end(), '.', '/');

    std::stringstream stream(path);
    std::string token;
    while (std::getline(stream, token, '/'))
    {
      if (token.empty())
      {
        continue;
      }
      if (!node->is_object())
      {
        return nullptr;
      }
      const auto it = node->find(token);
      if (it == node->end())
      {
        return nullptr;
      }
      node = &(*it);
    }
    return node;
  }

  nlohmann::json data_ = nlohmann::json::object();
};


#endif //DX_PCD_PREPROCESS_CONFIG_SERVER_H
