// SPDX-License-Identifier: MIT
//
// Device model registry.
//
// Every mock device registers a factory under a model name. Boards and the
// command line create devices by that name, so a new device needs no change
// outside its own source file:
//
//     class MyChip : public vsim::I2cRegDevice { ... };
//     VSIM_REGISTER_I2C_DEVICE("mychip", MyChip, "what it is")
//
// The device constructor takes `const vsim::Params&`: the key=value options
// given on the command line or by the board.

#ifndef VSIM_CORE_REGISTRY_H
#define VSIM_CORE_REGISTRY_H

#include <functional>
#include <map>
#include <memory>
#include <string>

namespace vsim {

class Params {
public:
    Params() {}

    // "a=1,b=text,flag" -> {a: "1", b: "text", flag: "1"}
    static Params parse(const std::string& text);

    void set(const std::string& key, const std::string& value) { values_[key] = value; }
    bool has(const std::string& key) const { return values_.count(key) != 0; }

    std::string str(const std::string& key, const std::string& def = "") const;
    long long   num(const std::string& key, long long def = 0) const;   // 0x.. and decimal
    double      real(const std::string& key, double def = 0) const;

    const std::map<std::string, std::string>& all() const { return values_; }

private:
    std::map<std::string, std::string> values_;
};

template <class Base>
class Registry {
public:
    typedef std::function<std::unique_ptr<Base>(const Params&)> Factory;

    struct Entry {
        Factory     factory;
        std::string description;
    };

    static std::map<std::string, Entry>& entries()
    {
        static std::map<std::string, Entry> map;
        return map;
    }

    static bool add(const std::string& model, Factory factory, const std::string& description)
    {
        entries()[model] = Entry{ factory, description };
        return true;
    }

    // Returns an empty pointer when the model is unknown.
    static std::unique_ptr<Base> create(const std::string& model, const Params& params)
    {
        auto it = entries().find(model);
        if (it == entries().end())
            return std::unique_ptr<Base>();
        return it->second.factory(params);
    }
};

#define VSIM_REGISTER_DEVICE(Base, model, Class, description) \
    static const bool vsim_registered_##Class = ::vsim::Registry<Base>::add( \
        model, [](const ::vsim::Params& p) { return std::unique_ptr<Base>(new Class(p)); }, description);

}

#endif
