// SPDX-License-Identifier: MIT

#include "host_memory.h"
#include "../core/log.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace vsim {

const uint64_t HostMemory::SIZE;

HostMemory::HostMemory()
    : fd_(-1)
    , base_(nullptr)
    , check_(true)
    , perm_(SIZE >> PAGE_SHIFT, 0)
{
}

HostMemory::~HostMemory()
{
    close();
}

int HostMemory::create(const std::string& path)
{
    close();

    int fd = ::open(path.c_str(), O_CREAT | O_RDWR | O_TRUNC, 0666);
    if (fd < 0)
        return -errno;

    if (ftruncate(fd, SIZE)) {
        int err = -errno;
        ::close(fd);
        return err;
    }

    void* p = mmap(nullptr, SIZE, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_NORESERVE, fd, 0);
    if (p == MAP_FAILED) {
        int err = -errno;
        ::close(fd);
        return err;
    }

    fd_ = fd;
    base_ = (uint8_t*)p;
    path_ = path;
    return 0;
}

void HostMemory::close()
{
    if (base_) {
        munmap(base_, SIZE);
        base_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

void HostMemory::clear()
{
    std::fill(perm_.begin(), perm_.end(), 0);

    // Give the pages back to the file system: the file reads as zeros again
    if (fd_ >= 0 && fallocate(fd_, FALLOC_FL_PUNCH_HOLE | FALLOC_FL_KEEP_SIZE, 0, SIZE)) {
        if (ftruncate(fd_, 0) || ftruncate(fd_, SIZE))
            VWARN("MEM", "unable to clear %s: %s", path_.c_str(), strerror(errno));
    }
}

void HostMemory::grant(uint32_t addr, uint32_t len, unsigned flags)
{
    uint64_t first = addr >> PAGE_SHIFT;
    uint64_t last = ((uint64_t)addr + len + (1u << PAGE_SHIFT) - 1) >> PAGE_SHIFT;

    for (uint64_t p = first; p < last && p < perm_.size(); p++)
        perm_[p] = (uint8_t)flags;
}

bool HostMemory::allowed(uint64_t addr, size_t len, unsigned flag) const
{
    if (!base_ || addr + len > SIZE)
        return false;
    if (!check_)
        return true;

    for (uint64_t p = addr >> PAGE_SHIFT; p <= (addr + len - 1) >> PAGE_SHIFT; p++) {
        if (!(perm_[p] & flag))
            return false;
    }
    return true;
}

bool HostMemory::write(uint64_t addr, const void* data, size_t len)
{
    if (len == 0)
        return true;
    if (!allowed(addr, len, ACC_WRITE))
        return false;

    memcpy(base_ + addr, data, len);
    return true;
}

bool HostMemory::read(uint64_t addr, void* data, size_t len) const
{
    if (len == 0)
        return true;
    if (!allowed(addr, len, ACC_READ))
        return false;

    memcpy(data, base_ + addr, len);
    return true;
}

}
