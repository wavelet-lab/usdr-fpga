// SPDX-License-Identifier: MIT
//
// Sample sources and sinks for the RF data ports.
//
// A source produces the complex samples an ADC would deliver, a sink takes
// the samples a DAC would get. Samples are 16-bit full scale; a port scales
// them to the width of its converter.
//
// Sources are created from a specification string, "kind[:key=value,...]":
//
//   tone[:freq=0.03125,ampl=0.5,phase=0]   complex tone, freq in cycles per
//                                          sample (-0.5 .. 0.5), ampl 0 .. 1
//   file:path=iq.bin[,fmt=ci16]            interleaved I/Q file, played in a
//                                          loop; fmt: ci16, ci8, cf32
//   ramp[:step=1]                          I counts up, Q counts down
//   zero                                   silence
//
// The path of a file source may also be given directly: "file:iq.bin".

#ifndef VSIM_STREAM_SAMPLE_SOURCE_H
#define VSIM_STREAM_SAMPLE_SOURCE_H

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace vsim {

struct Iq {
    int16_t i;
    int16_t q;
};

class SampleSource {
public:
    virtual ~SampleSource() {}

    virtual Iq next() = 0;

    // Start again from the first sample.
    virtual void rewind() {}

    // Returns an empty pointer and fills `error` when the specification is wrong.
    // `channel` shifts the phase of generated signals so channels differ.
    static std::unique_ptr<SampleSource> create(const std::string& spec, unsigned channel, std::string* error);
};

class ToneSource : public SampleSource {
public:
    ToneSource(double freq, double ampl, double phase);

    Iq next() override;
    void rewind() override { n_ = 0; }

private:
    double   freq_;
    double   ampl_;
    double   phase_;
    uint64_t n_;
};

class RampSource : public SampleSource {
public:
    explicit RampSource(int step) : step_(step), v_(0) {}

    Iq next() override;
    void rewind() override { v_ = 0; }

private:
    int     step_;
    int16_t v_;
};

class ZeroSource : public SampleSource {
public:
    Iq next() override { return Iq{ 0, 0 }; }
};

// The whole file is loaded at start and repeated for ever.
class FileSource : public SampleSource {
public:
    // False: the file cannot be read or holds no complete sample.
    bool load(const std::string& path, const std::string& fmt, std::string* error);

    Iq next() override;
    void rewind() override { pos_ = 0; }

    size_t size() const { return data_.size(); }

private:
    std::vector<Iq> data_;
    size_t          pos_ = 0;
};

class SampleSink {
public:
    virtual ~SampleSink() {}

    virtual void put(Iq s) = 0;
};

// Interleaved 16-bit I/Q (ci16) file.
class FileSink : public SampleSink {
public:
    FileSink();
    ~FileSink();

    bool open(const std::string& path);
    void put(Iq s) override;

private:
    FILE* f_;
};

}

#endif
