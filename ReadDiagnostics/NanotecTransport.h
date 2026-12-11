#pragma once

#include "NanotecTypes.h"

namespace nanotec {

class Transport {
public:
    virtual bool send(const Frame& frame) = 0;
    virtual ~Transport() = default;
};

} // namespace nanotec
