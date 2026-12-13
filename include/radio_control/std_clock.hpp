// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// The Clock for a hosted application: std::chrono::steady_clock and
// std::this_thread::sleep_for. Header only; an embedded image does not
// include it.

#include "radio_control/clock.hpp"

#include <chrono>
#include <cstdint>
#include <thread>

namespace radio_control
{

class StdClock final : public Clock
{
public:
    StdClock() noexcept = default;

    [[nodiscard]] std::uint32_t now_ms() const noexcept override
    {
        const auto elapsed = std::chrono::steady_clock::now().time_since_epoch();
        return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());
    }

    void sleep_ms(const std::uint32_t milliseconds) noexcept override
    {
        std::this_thread::sleep_for(std::chrono::milliseconds{milliseconds});
    }
};

} // namespace radio_control
