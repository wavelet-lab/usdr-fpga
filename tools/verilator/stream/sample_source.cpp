// SPDX-License-Identifier: MIT

#include "sample_source.h"
#include "../core/registry.h"

#include <cerrno>
#include <cmath>
#include <cstring>

namespace vsim {

////////////////////////////////////////////////////////////////////////////////

ToneSource::ToneSource(double freq, double ampl, double phase)
    : freq_(freq)
    , ampl_(ampl < 0 ? 0 : ampl > 1 ? 1 : ampl)
    , phase_(phase)
    , n_(0)
{
}

Iq ToneSource::next()
{
    // The fractional part keeps the argument small however long the run is
    double cyc = freq_ * (double)n_;
    cyc -= floor(cyc);
    double a = 2.0 * M_PI * (cyc + phase_);
    n_++;

    Iq s;
    s.i = (int16_t)lrint(32767.0 * ampl_ * cos(a));
    s.q = (int16_t)lrint(32767.0 * ampl_ * sin(a));
    return s;
}

Iq RampSource::next()
{
    Iq s;
    s.i = v_;
    s.q = (int16_t)~v_;
    v_ = (int16_t)(v_ + step_);
    return s;
}

////////////////////////////////////////////////////////////////////////////////

static int16_t clip16(double v)
{
    return v > 32767.0 ? 32767 : v < -32768.0 ? -32768 : (int16_t)lrint(v);
}

bool FileSource::load(const std::string& path, const std::string& fmt, std::string* error)
{
    unsigned width;
    if (fmt == "ci16")
        width = 2;
    else if (fmt == "ci8")
        width = 1;
    else if (fmt == "cf32")
        width = 4;
    else {
        *error = "unknown sample format `" + fmt + "' (ci16, ci8, cf32)";
        return false;
    }

    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        *error = path + ": " + strerror(errno);
        return false;
    }

    std::vector<uint8_t> raw;
    uint8_t buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
        raw.insert(raw.end(), buf, buf + n);
    fclose(f);

    size_t count = raw.size() / (2 * width);
    if (count == 0) {
        *error = path + ": no complete I/Q sample";
        return false;
    }

    data_.resize(count);
    for (size_t k = 0; k < count; k++) {
        const uint8_t* p = raw.data() + k * 2 * width;
        if (width == 2) {
            int16_t v[2];
            memcpy(v, p, 4);
            data_[k] = Iq{ v[0], v[1] };
        } else if (width == 1) {
            data_[k] = Iq{ (int16_t)((int8_t)p[0] * 256), (int16_t)((int8_t)p[1] * 256) };
        } else {
            float v[2];
            memcpy(v, p, 8);
            data_[k] = Iq{ clip16(v[0] * 32767.0), clip16(v[1] * 32767.0) };
        }
    }

    pos_ = 0;
    return true;
}

Iq FileSource::next()
{
    Iq s = data_[pos_];
    if (++pos_ == data_.size())
        pos_ = 0;
    return s;
}

////////////////////////////////////////////////////////////////////////////////

std::unique_ptr<SampleSource> SampleSource::create(const std::string& spec, unsigned channel, std::string* error)
{
    size_t colon = spec.find(':');
    std::string kind = spec.substr(0, colon);
    std::string rest = (colon == std::string::npos) ? "" : spec.substr(colon + 1);
    Params p = Params::parse(rest);

    if (kind == "tone") {
        return std::unique_ptr<SampleSource>(new ToneSource(
            p.real("freq", 1.0 / 32), p.real("ampl", 0.5), p.real("phase", 0.125 * channel)));
    }
    if (kind == "ramp")
        return std::unique_ptr<SampleSource>(new RampSource((int)p.num("step", 1)));
    if (kind == "zero")
        return std::unique_ptr<SampleSource>(new ZeroSource());
    if (kind == "file") {
        std::string path = p.str("path");
        if (path.empty() && rest.find('=') == std::string::npos)
            path = rest;
        if (path.empty()) {
            *error = "file source needs a path: file:path=<name>[,fmt=ci16]";
            return std::unique_ptr<SampleSource>();
        }

        std::unique_ptr<FileSource> f(new FileSource());
        if (!f->load(path, p.str("fmt", "ci16"), error))
            return std::unique_ptr<SampleSource>();
        return std::unique_ptr<SampleSource>(f.release());
    }

    *error = "unknown sample source `" + kind + "' (tone, file, ramp, zero)";
    return std::unique_ptr<SampleSource>();
}

////////////////////////////////////////////////////////////////////////////////

FileSink::FileSink()
    : f_(nullptr)
{
}

FileSink::~FileSink()
{
    if (f_)
        fclose(f_);
}

bool FileSink::open(const std::string& path)
{
    if (f_)
        fclose(f_);
    f_ = fopen(path.c_str(), "wb");
    return f_ != nullptr;
}

void FileSink::put(Iq s)
{
    if (f_)
        fwrite(&s, sizeof(s), 1, f_);
}

}
