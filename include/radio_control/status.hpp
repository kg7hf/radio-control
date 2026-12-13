// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// The result of a radio-control operation.
//
// Its own small vocabulary, so this library depends on nothing but the C++
// standard library. The codes match modem-core-full's modem::common::StatusCode
// one for one, so an application that uses those maps them by name at its
// boundary. Messages are static strings: nothing here allocates.

#include <cstdint>
#include <cstdlib>
#include <expected>
#include <utility>

namespace radio_control
{

enum class [[nodiscard("check the StatusCode; a dropped error is a silent failure")]] StatusCode : std::uint8_t
{
    ok = 0,
    invalid_argument,
    invalid_configuration,
    buffer_too_small,
    unavailable,
    io_error,
    timeout,
    busy,
    internal_error
};

struct [[nodiscard]] Status
{
    StatusCode code{StatusCode::ok};
    const char* message{"ok"};

    [[nodiscard]] constexpr bool is_ok() const noexcept
    {
        return code == StatusCode::ok;
    }

    [[nodiscard]] static constexpr Status success() noexcept
    {
        return {};
    }
};

// A value or the Status saying why there is none. value() on an error is a
// programming error and stops the program: check has_value() first.
template <typename T> class [[nodiscard]] Result
{
public:
    using value_type = T;
    using error_type = Status;

    constexpr Result(T value) noexcept : mResult{std::move(value)} {}

    constexpr Result(Status error) noexcept : mResult{std::unexpected(error)} {}

    [[nodiscard]] constexpr bool has_value() const noexcept
    {
        return mResult.has_value();
    }

    [[nodiscard]] constexpr explicit operator bool() const noexcept
    {
        return mResult.has_value();
    }

    [[nodiscard]] constexpr const T& value() const& noexcept
    {
        if (!mResult)
        {
            std::abort();
        }

        return *mResult;
    }

    [[nodiscard]] constexpr Status error() const noexcept
    {
        return mResult.has_value() ? Status::success() : mResult.error();
    }

private:
    std::expected<T, Status> mResult;
};

} // namespace radio_control
