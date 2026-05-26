#ifndef NEW_SYSTEM_ACTIVITY_COMMON_SIMPLE_CONFIG_HPP
#define NEW_SYSTEM_ACTIVITY_COMMON_SIMPLE_CONFIG_HPP

#include <cstdint>
#include <fstream>
#include <map>
#include <string>

namespace newsys
{

class SimpleConfig
{
public:
    bool Load(const std::string& path)
    {
        std::ifstream in(path);
        if (!in.is_open())
        {
            return false;
        }

        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
            {
                continue;
            }

            const auto pos = line.find('=');
            if (pos == std::string::npos)
            {
                continue;
            }

            values_[Trim(line.substr(0, pos))] = Trim(line.substr(pos + 1));
        }
        return true;
    }

    std::string GetString(const std::string& key, const std::string& default_value = "") const
    {
        auto it = values_.find(key);
        return it == values_.end() ? default_value : it->second;
    }

    uint32_t GetUInt32(const std::string& key, uint32_t default_value = 0) const
    {
        auto it = values_.find(key);
        return it == values_.end() ? default_value : static_cast<uint32_t>(std::stoul(it->second));
    }

    uint64_t GetUInt64(const std::string& key, uint64_t default_value = 0) const
    {
        auto it = values_.find(key);
        return it == values_.end() ? default_value : static_cast<uint64_t>(std::stoull(it->second));
    }

    bool GetBool(const std::string& key, bool default_value = false) const
    {
        auto it = values_.find(key);
        if (it == values_.end())
        {
            return default_value;
        }
        return it->second == "1" || it->second == "true" || it->second == "TRUE" || it->second == "on";
    }

private:
    static std::string Trim(std::string value)
    {
        while (!value.empty() && (value.front() == ' ' || value.front() == '\t' || value.front() == '\r'))
        {
            value.erase(value.begin());
        }
        while (!value.empty() && (value.back() == ' ' || value.back() == '\t' || value.back() == '\r'))
        {
            value.pop_back();
        }
        return value;
    }

    std::map<std::string, std::string> values_;
};

}  // namespace newsys

#endif
