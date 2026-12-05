// SPDX-License-Identifier: MIT

#include "registry.h"

#include <cstdlib>

namespace vsim {

Params Params::parse(const std::string& text)
{
    Params p;
    size_t pos = 0;

    while (pos < text.size()) {
        size_t end = text.find(',', pos);
        if (end == std::string::npos)
            end = text.size();

        std::string item = text.substr(pos, end - pos);
        size_t eq = item.find('=');
        if (!item.empty()) {
            if (eq == std::string::npos)
                p.set(item, "1");
            else
                p.set(item.substr(0, eq), item.substr(eq + 1));
        }
        pos = end + 1;
    }
    return p;
}

std::string Params::str(const std::string& key, const std::string& def) const
{
    auto it = values_.find(key);
    return it == values_.end() ? def : it->second;
}

long long Params::num(const std::string& key, long long def) const
{
    auto it = values_.find(key);
    return it == values_.end() ? def : strtoll(it->second.c_str(), nullptr, 0);
}

double Params::real(const std::string& key, double def) const
{
    auto it = values_.find(key);
    return it == values_.end() ? def : strtod(it->second.c_str(), nullptr);
}

}
