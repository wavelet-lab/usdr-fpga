// SPDX-License-Identifier: MIT

#include "lms6_port.h"

namespace vsim {

static int16_t sext12(unsigned v)
{
    return (int16_t)((v & 0x800) ? (int)(v & 0xfff) - 0x1000 : (int)(v & 0xfff));
}

Lms6RxPort::Lms6RxPort(const Lms6RxPins& pins, bool i_sel)
    : pins_(pins)
    , i_sel_(i_sel)
{
    reset();
}

void Lms6RxPort::reset()
{
    cur_ = Iq{ 0, 0 };
    sel_ = false;
    count_ = 0;
    if (src_)
        src_->rewind();
    *pins_.data = 0;
    *pins_.iqsel = 0;
}

void Lms6RxPort::sample()
{
    sel_ = !sel_;
    if (sel_) {
        cur_ = src_ ? src_->next() : Iq{ 0, 0 };
        count_++;
    }
}

void Lms6RxPort::drive()
{
    *pins_.iqsel = (sel_ == i_sel_);
    *pins_.data = (uint16_t)(((sel_ ? cur_.i : cur_.q) >> 4) & 0xfff);
}

Lms6TxPort::Lms6TxPort(const Lms6TxPins& pins, bool i_sel)
    : pins_(pins)
    , i_sel_(i_sel)
{
    reset();
}

void Lms6TxPort::reset()
{
    i_ = 0;
    have_i_ = false;
    count_ = 0;
}

void Lms6TxPort::sample()
{
    if (!*pins_.enable) {
        have_i_ = false;
        return;
    }

    int16_t v = (int16_t)(sext12(*pins_.data) * 16);
    if ((bool)*pins_.iqsel == i_sel_) {
        i_ = v;
        have_i_ = true;
    } else if (have_i_) {
        have_i_ = false;
        count_++;
        if (sink_)
            sink_->put(Iq{ i_, v });
    }
}

}
