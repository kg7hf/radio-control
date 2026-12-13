// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// The byte link a radio protocol talks over, supplied by the application: a
// native serial port on the PC, the USB host's serial port on the modem.

#include "radio_control/status.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace radio_control
{

// Narrow synchronous serial seam for a radio protocol owner. One control
// thread drives every call; CI-V acknowledgments carry no request ID, so the
// port is never shared or pipelined. The bound link outlives its protocol
// owner, including the owner destructor's best-effort unkey. Implementations
// bind their endpoint shape and serial options themselves: the protocol never
// sees them.
class SerialLink
{
public:
    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;
    SerialLink(SerialLink&&) = delete;
    SerialLink& operator=(SerialLink&&) = delete;

    // Opens the named endpoint with the implementation's radio-safe options.
    // Called lazily before the first transaction; never tunes or keys.
    [[nodiscard]] virtual Status open(const char* device, std::uint32_t baud) noexcept = 0;
    // Reports protocol readiness only: a retained raw handle from a partially
    // completed open is NOT open here, so no caller ever writes to an
    // unconfigured endpoint. close_checked() retires that handle regardless.
    [[nodiscard]] virtual bool is_open() const noexcept = 0;
    // Nonblocking: returns 0..output.size() immediately available bytes.
    [[nodiscard]] virtual Result<std::size_t> read_available(std::span<std::byte> output) noexcept = 0;
    [[nodiscard]] virtual Status write_all(std::span<const std::byte> bytes) noexcept = 0;
    // Checked endpoint retirement for the provider that owns the transport.
    // Acts on the actual handle, including one a failed open retained. An
    // already closed link closes successfully again. A failed close KEEPS the
    // endpoint authority so the same owner retries close alone. Never issues
    // protocol traffic.
    [[nodiscard]] virtual Status close_checked() noexcept = 0;

protected:
    SerialLink() noexcept = default;
    ~SerialLink() = default;
};

} // namespace radio_control
