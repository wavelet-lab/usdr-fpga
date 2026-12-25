// SPDX-License-Identifier: MIT

#include "board.h"
#include "../core/log.h"

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fcntl.h>
#include <unistd.h>

namespace vsim {

Board::Board()
    : master_(nullptr)
    , mem_(nullptr)
    , log_(nullptr)
{
}

Board::~Board()
{
}

bool Board::init(const BoardOptions& opt, HostMemory* mem, TlpLog* log, std::string* error)
{
    mem_ = mem;
    log_ = log;

    if (!build(opt, error))
        return false;
    if (!apply_overrides(opt, error))
        return false;
    connect_clocks();

    // The gateware loads its ROM images ($readmemh) from the current
    // directory when the initial blocks run, on the first evaluation.
    int cwd = open(".", O_RDONLY | O_DIRECTORY);
#ifdef VSIM_DATA_DIR
    if (chdir(VSIM_DATA_DIR))
        VWARN("BOARD", "no ROM image directory %s", VSIM_DATA_DIR);
#endif
    kernel_->settle();
    if (cwd >= 0) {
        if (fchdir(cwd))
            VWARN("BOARD", "unable to return to the start directory");
        close(cwd);
    }

    pcie_->configure(opt.pcie);
    pcie_->set_time_source(kernel_.get());

    if (opt.usb && !usb_) {
        *error = std::string("the ") + name() + " board model has no USB";
        return false;
    }
    if (usb_) {
        usb_->set_time_source(kernel_.get());
        usb_->set_high_speed(!opt.usb_full_speed);
        usb_->set_inject(opt.usb_inject);
        if (opt.usb && !opt.usb_dump.empty() && !usb_->open_log(opt.usb_dump, opt.usb_dump_append)) {
            *error = "unable to create " + opt.usb_dump;
            return false;
        }
    }
    return true;
}

void Board::power_on_reset()
{
    set_reset(true);
    kernel_->run_cycles(master_, 32);
    kernel_->reset_components();
    kernel_->run_cycles(master_, 32);
    set_reset(false);
    kernel_->run_cycles(master_, 32);
}

void Board::add_i2c(I2cBus* bus, const std::string& note)
{
    i2c_.push_back(bus);
    i2c_notes_.push_back(BusNote{ bus->name(), note, {} });
}

void Board::add_spi(SpiBus* bus, const std::string& note)
{
    spi_.push_back(bus);
    spi_notes_.push_back(BusNote{ bus->name(), note, {} });
}

void Board::add_uart(UartBus* bus, const std::string& note)
{
    uart_.push_back(bus);
    uart_notes_.push_back(BusNote{ bus->name(), note, {} });
}

void Board::add_rffe(RffeBus* bus, const std::string& note)
{
    rffe_.push_back(bus);
    rffe_notes_.push_back(BusNote{ bus->name(), note, {} });
}

bool Board::populate_i2c(unsigned bus, uint8_t addr, const std::string& model, const std::string& params)
{
    char text[96];
    snprintf(text, sizeof(text), "0x%02x %s%s%s", addr, model.c_str(), params.empty() ? "" : ",", params.c_str());
    i2c_notes_[bus].devices.push_back(text);
    return i2c_[bus]->attach(addr, model, Params::parse(params));
}

bool Board::populate_spi(unsigned bus, const std::string& model, const std::string& params)
{
    spi_notes_[bus].devices.push_back(model + (params.empty() ? "" : "," + params));
    return spi_[bus]->attach(model, Params::parse(params));
}

bool Board::populate_uart(unsigned bus, const std::string& model, const std::string& params)
{
    uart_notes_[bus].devices.push_back(model + (params.empty() ? "" : "," + params));
    return uart_[bus]->attach(model, Params::parse(params));
}

bool Board::populate_rffe(unsigned bus, uint8_t usid, const std::string& model, const std::string& params)
{
    char text[96];
    snprintf(text, sizeof(text), "0x%x %s%s%s", usid, model.c_str(), params.empty() ? "" : ",", params.c_str());
    rffe_notes_[bus].devices.push_back(text);
    return rffe_[bus]->attach(usid, model, Params::parse(params));
}

std::string Board::describe_buses() const
{
    std::string out;
    const struct {
        const char* kind;
        const std::vector<BusNote>* notes;
    } sets[] = { { "i2c", &i2c_notes_ }, { "spi", &spi_notes_ }, { "uart", &uart_notes_ }, { "rffe", &rffe_notes_ } };

    for (const auto& s : sets) {
        for (size_t i = 0; i < s.notes->size(); i++) {
            const BusNote& n = (*s.notes)[i];
            out += "  " + std::string(s.kind) + " " + std::to_string(i) + "  " + n.note + "\n";
            for (const std::string& d : n.devices)
                out += "           " + d + "\n";
            if (n.devices.empty())
                out += "           (empty)\n";
        }
    }
    return out;
}

// "BUS[:ADDR]=model[,options]"
static bool split_spec(const std::string& spec, bool with_addr, unsigned* bus, unsigned* addr,
                       std::string* model, std::string* params)
{
    size_t eq = spec.find('=');
    if (eq == std::string::npos)
        return false;

    std::string where = spec.substr(0, eq);
    std::string what = spec.substr(eq + 1);
    char* end = nullptr;

    *bus = (unsigned)strtoul(where.c_str(), &end, 0);
    if (end == where.c_str())
        return false;
    if (with_addr) {
        if (*end != ':')
            return false;
        const char* a = end + 1;
        *addr = (unsigned)strtoul(a, &end, 0);
        if (end == a)
            return false;
    }
    if (*end)
        return false;

    size_t comma = what.find(',');
    *model = what.substr(0, comma);
    *params = (comma == std::string::npos) ? "" : what.substr(comma + 1);
    return !model->empty();
}

namespace {

// Placeholders for "none": an address nobody answers / a silent chip
class NoI2c : public I2cDevice {
public:
    bool start(bool) override { return false; }
    bool write(uint8_t) override { return false; }
    uint8_t read() override { return 0xff; }
};

class NoSpi : public SpiDevice {
public:
    void bit_in(unsigned, bool) override {}
};

}

bool Board::apply_overrides(const BoardOptions& opt, std::string* error)
{
    unsigned bus, addr = 0;
    std::string model, params;

    for (const std::string& s : opt.i2c) {
        if (!split_spec(s, true, &bus, &addr, &model, &params) || bus >= i2c_.size() || addr > 0x7f) {
            *error = "bad I2C device `" + s + "': BUS:ADDR=model[,options], " +
                     std::to_string(i2c_.size()) + " bus(es) on this board";
            return false;
        }
        if (model == "none") {
            i2c_[bus]->attach((uint8_t)addr, std::unique_ptr<I2cDevice>(new NoI2c()));
        } else if (!i2c_[bus]->attach((uint8_t)addr, model, Params::parse(params))) {
            *error = "unknown I2C device model `" + model + "' (see --list-devices)";
            return false;
        }
    }

    for (const std::string& s : opt.spi) {
        if (!split_spec(s, false, &bus, &addr, &model, &params) || bus >= spi_.size()) {
            *error = "bad SPI device `" + s + "': BUS=model[,options], " +
                     std::to_string(spi_.size()) + " bus(es) on this board";
            return false;
        }
        if (model == "none") {
            spi_[bus]->attach(std::unique_ptr<SpiDevice>(new NoSpi()));
        } else if (!spi_[bus]->attach(model, Params::parse(params))) {
            *error = "unknown SPI device model `" + model + "' (see --list-devices)";
            return false;
        }
    }

    for (const std::string& s : opt.uart) {
        if (!split_spec(s, false, &bus, &addr, &model, &params) || bus >= uart_.size()) {
            *error = "bad UART device `" + s + "': BUS=model[,options], " +
                     std::to_string(uart_.size()) + " bus(es) on this board";
            return false;
        }
        if (model == "none") {
            uart_[bus]->attach(std::unique_ptr<UartDevice>(new UartDevice()));
        } else if (!uart_[bus]->attach(model, Params::parse(params))) {
            *error = "unknown UART device model `" + model + "' (see --list-devices)";
            return false;
        }
    }

    // USID 0 is the broadcast address
    for (const std::string& s : opt.rffe) {
        if (!split_spec(s, true, &bus, &addr, &model, &params) || bus >= rffe_.size() || addr < 1 || addr > 0xf) {
            *error = "bad RFFE device `" + s + "': BUS:USID=model[,options], USID 1..15, " +
                     std::to_string(rffe_.size()) + " bus(es) on this board";
            return false;
        }
        if (model == "none") {
            rffe_[bus]->detach((uint8_t)addr);
        } else if (!rffe_[bus]->attach((uint8_t)addr, model, Params::parse(params))) {
            *error = "unknown RFFE device model `" + model + "' (see --list-devices)";
            return false;
        }
    }
    return true;
}

uint32_t usr_access_timestamp()
{
    // ddddd_MMMM_yyyyyy_hhhhh_mmmmmm_ssssss, years since 2000
    time_t now = time(nullptr);
    struct tm tm;
    gmtime_r(&now, &tm);

    return ((uint32_t)tm.tm_mday << 27) | ((uint32_t)(tm.tm_mon + 1) << 23) |
           ((uint32_t)((tm.tm_year - 100) & 0x3f) << 17) | ((uint32_t)tm.tm_hour << 12) |
           ((uint32_t)tm.tm_min << 6) | (uint32_t)tm.tm_sec;
}

}
