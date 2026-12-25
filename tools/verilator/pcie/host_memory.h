// SPDX-License-Identifier: MIT
//
// Host physical memory seen by the simulated device.
//
// The 4 GiB (32-bit) address space is one sparse file, mapped by the daemon
// and by the client library. A DMA buffer is simply a range of that file, so
// its content can also be inspected with any tool that reads the file.
//
// Bus mastering is checked like an IOMMU would do: the client grants read
// and/or write access to a range (VPT_MMAP_REGON_32) before it gives the
// address to the device; any other access is reported and dropped.

#ifndef VSIM_PCIE_HOST_MEMORY_H
#define VSIM_PCIE_HOST_MEMORY_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vsim {

class HostMemory {
public:
    enum { PAGE_SHIFT = 12 };
    enum Access { ACC_READ = 1, ACC_WRITE = 2 };

    static const uint64_t SIZE = 0x100000000ull;

    HostMemory();
    ~HostMemory();

    // Creates (truncates) the backing file. Returns 0 or -errno.
    int create(const std::string& path);
    void close();

    // Drop all grants and the file content (new client session).
    void clear();

    void set_check(bool on) { check_ = on; }

    // Device access rights of [addr, addr + len); flags: ACC_READ | ACC_WRITE, 0 revokes.
    void grant(uint32_t addr, uint32_t len, unsigned flags);

    // Device accesses. False: the range is not granted (nothing is copied).
    bool write(uint64_t addr, const void* data, size_t len);
    bool read(uint64_t addr, void* data, size_t len) const;

    const std::string& path() const { return path_; }

private:
    bool allowed(uint64_t addr, size_t len, unsigned flag) const;

    std::string          path_;
    int                  fd_;
    uint8_t*             base_;
    bool                 check_;
    std::vector<uint8_t> perm_;   // per page
};

}

#endif
