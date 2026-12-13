// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// Time for a radio protocol, supplied by the application: reply deadlines,
// the software TX limit and settle delays. std_clock.hpp is the one for a
// hosted application; an RTOS supplies its own (tick count, task delay).

#include <cstdint>

namespace radio_control
{

class Clock
{
public:
    Clock(const Clock&) = delete;
    Clock& operator=(const Clock&) = delete;
    Clock(Clock&&) = delete;
    Clock& operator=(Clock&&) = delete;

    // Monotonic milliseconds. They may wrap at 32 bits: callers compare
    // elapsed intervals with unsigned subtraction, correct for intervals
    // shorter than half the range (about 24.8 days).
    [[nodiscard]] virtual std::uint32_t now_ms() const noexcept = 0;
    // Blocks the calling (control) thread for at least this long.
    virtual void sleep_ms(std::uint32_t milliseconds) noexcept = 0;

protected:
    Clock() noexcept = default;
    ~Clock() = default;
};

} // namespace radio_control
