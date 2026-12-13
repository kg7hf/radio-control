// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// A simulated IC-9100 behind a SerialLink, for tests: it keeps the radio's own
// state - both VFOs and which is selected, split, the tuner, mode, transmit,
// data mode and data input - and answers every CI-V command the protocol sends
// from that state. Moved from the "fake-civ-radio" endpoint of modem-terminal's
// tests/modules/radio/icom/fake_civ_link.hpp at 1ebbdd7 (its scripted
// endpoints stay in modem-terminal with the module's lifecycle tests).
//
// Every command is echoed back first, as the CI-V interface does, and the
// reply is armed only after the command is written.

#include "radio_control/serial_link.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <utility>
#include <vector>

namespace radio_control_tests
{

using radio_control::Result;
using radio_control::Status;
using radio_control::StatusCode;

class SimulatedIcomRadio final : public radio_control::SerialLink
{
public:
    SimulatedIcomRadio() noexcept = default;

    [[nodiscard]] Status open(const char* /*device*/, std::uint32_t /*baud*/) noexcept override
    {
        mReady = true;
        return Status::success();
    }

    [[nodiscard]] bool is_open() const noexcept override { return mReady; }

    [[nodiscard]] Result<std::size_t> read_available(std::span<std::byte> output) noexcept override
    {
        const auto count = std::min(mPending.size(), output.size());
        std::copy_n(mPending.begin(), count, output.begin());
        mPending.erase(mPending.begin(), mPending.begin() + static_cast<std::ptrdiff_t>(count));
        return count;
    }

    [[nodiscard]] Status write_all(std::span<const std::byte> bytes) noexcept override
    {
        mPending.insert(mPending.end(), bytes.begin(), bytes.end());
        const auto reply = answer(bytes);
        mPending.insert(mPending.end(), reply.begin(), reply.end());
        return Status::success();
    }

    [[nodiscard]] Status close_checked() noexcept override
    {
        mReady = false;
        return Status::success();
    }

    [[nodiscard]] bool transmitting() const noexcept { return mTransmit; }
    [[nodiscard]] std::uint64_t frequency_hz() const noexcept { return mVfoBSelected ? mVfoBHz : mVfoAHz; }
    [[nodiscard]] std::uint64_t vfo_b_hz() const noexcept { return mVfoBHz; }
    [[nodiscard]] bool split() const noexcept { return mSplit; }
    [[nodiscard]] bool tuner_inline() const noexcept { return mTunerInline; }
    [[nodiscard]] std::uint64_t last_tx_hz() const noexcept { return mLastTxHz; }
    [[nodiscard]] unsigned tuner_writes() const noexcept { return mTunerWrites; }
    void fail_next_split_readback() noexcept { mFailSplitReadback = true; }
    void fail_next_tuner_readback() noexcept { mFailTunerReadback = true; }
    void ignore_next_vfo_b_select() noexcept { mIgnoreVfoBSelect = true; }
    // The IC-9100 recalls the tuner per band: every tune puts it back in line.
    void recall_tuner_on_tune() noexcept { mRecallTuner = true; }
    // The operator turns the dial or sets split: the radio moves without a command.
    void set_front_panel_frequency(std::uint64_t hertz) noexcept { active_frequency() = hertz; }
    void set_front_panel_split(bool split) noexcept { mSplit = split; }

private:
    [[nodiscard]] std::uint64_t& active_frequency() noexcept { return mVfoBSelected ? mVfoBHz : mVfoAHz; }

    [[nodiscard]] static std::vector<std::byte> reply(std::initializer_list<unsigned> payload)
    {
        std::vector<std::byte> result{std::byte{0xFE}, std::byte{0xFE}, std::byte{0xE0}, std::byte{0x7C}};
        for (const auto value : payload)
        {
            result.push_back(static_cast<std::byte>(value));
        }
        result.push_back(std::byte{0xFD});
        return result;
    }

    [[nodiscard]] static std::vector<std::byte> acknowledgment() { return reply({0xFBU}); }

    // Five little-endian BCD bytes, as CI-V carries frequency.
    [[nodiscard]] static std::uint64_t decode_frequency(std::span<const std::byte> bcd)
    {
        std::uint64_t hertz = 0U;
        for (auto index = bcd.size(); index > 0U; --index)
        {
            const auto value = std::to_integer<unsigned>(bcd[index - 1U]);
            hertz = hertz * 100U + (value >> 4U) * 10U + (value & 0x0FU);
        }
        return hertz;
    }

    static void encode_frequency(std::uint64_t hertz, std::vector<std::byte>& out)
    {
        for (int index = 0; index < 5; ++index)
        {
            const auto pair = static_cast<unsigned>(hertz % 100U);
            out.push_back(static_cast<std::byte>(((pair / 10U) << 4U) | (pair % 10U)));
            hertz /= 100U;
        }
    }

    // The radio's reply to one controller frame FE FE 7C E0 <body> FD.
    [[nodiscard]] std::vector<std::byte> answer(std::span<const std::byte> frame_bytes)
    {
        if (frame_bytes.size() < 5U || frame_bytes[2] != std::byte{0x7C} || frame_bytes.back() != std::byte{0xFD})
        {
            return reply({0xFAU});
        }
        const auto body = frame_bytes.subspan(4U, frame_bytes.size() - 5U);
        const auto is = [&](std::initializer_list<unsigned> prefix, std::size_t size)
        {
            if (body.size() != size || prefix.size() > size)
            {
                return false;
            }
            return std::ranges::equal(prefix, body.first(prefix.size()), [](unsigned left, std::byte right) { return left == std::to_integer<unsigned>(right); });
        };
        const auto at = [&](std::size_t index) { return std::to_integer<unsigned>(body[index]); };

        if (is({0x1CU, 0x00U}, 2U))
        {
            return reply({0x1CU, 0x00U, mTransmit ? 1U : 0U});
        }
        if (is({0x1CU, 0x00U}, 3U) && at(2) <= 1U)
        {
            const bool key = at(2) == 1U;
            if (key)
            {
                mLastTxHz = mSplit ? (mVfoBSelected ? mVfoAHz : mVfoBHz) : frequency_hz();
            }
            mTransmit = key;
            return acknowledgment();
        }
        if (is({0x05U}, 6U))
        {
            // Retuning a keyed transmitter is refused, as the protocol expects.
            if (mTransmit)
            {
                return reply({0xFAU});
            }
            active_frequency() = decode_frequency(body.subspan(1U));
            if (mRecallTuner)
            {
                mTunerInline = true;
            }
            return acknowledgment();
        }
        if (is({0x03U}, 1U))
        {
            std::vector<std::byte> result{std::byte{0xFE}, std::byte{0xFE}, std::byte{0xE0}, std::byte{0x7C}, std::byte{0x03}};
            encode_frequency(frequency_hz(), result);
            result.push_back(std::byte{0xFD});
            return result;
        }
        if (is({0x06U}, 3U))
        {
            mMode = at(1);
            mFilter = at(2);
            return acknowledgment();
        }
        if (is({0x04U}, 1U))
        {
            return reply({0x04U, mMode, mFilter});
        }
        if (is({0x07U}, 2U) && at(1) <= 1U && !mTransmit)
        {
            const bool vfo_b = at(1) == 1U;
            if (!vfo_b || !std::exchange(mIgnoreVfoBSelect, false))
            {
                mVfoBSelected = vfo_b;
            }
            return acknowledgment();
        }
        if (is({0x0FU}, 1U))
        {
            return reply({0x0FU, std::exchange(mFailSplitReadback, false) ? 2U : mSplit ? 1U : 0U});
        }
        if (is({0x0FU}, 2U) && at(1) <= 1U && !mTransmit)
        {
            mSplit = at(1) == 1U;
            return acknowledgment();
        }
        if (is({0x1CU, 0x01U}, 2U))
        {
            return reply({0x1CU, 0x01U, std::exchange(mFailTunerReadback, false) ? 2U : mTunerInline ? 1U : 0U});
        }
        if (is({0x1CU, 0x01U}, 3U) && at(2) <= 1U && !mTransmit)
        {
            ++mTunerWrites;
            mTunerInline = at(2) == 1U;
            return acknowledgment();
        }
        if (is({0x1AU, 0x06U}, 2U))
        {
            return reply({0x1AU, 0x06U, mDataMode, mDataFilter});
        }
        if (is({0x1AU, 0x06U}, 4U))
        {
            mDataMode = at(2);
            mDataFilter = at(3);
            return acknowledgment();
        }
        if (is({0x1AU, 0x05U, 0x00U, 0x57U}, 4U))
        {
            return reply({0x1AU, 0x05U, 0x00U, 0x57U, mDataInput});
        }
        if (is({0x1AU, 0x05U, 0x00U, 0x57U}, 5U))
        {
            mDataInput = at(4);
            return acknowledgment();
        }
        return reply({0xFAU});
    }

    std::vector<std::byte> mPending{};
    bool mReady{};
    bool mTransmit{};
    std::uint64_t mVfoAHz{7'102'000U};
    std::uint64_t mVfoBHz{5'357'000U};
    std::uint64_t mLastTxHz{};
    bool mVfoBSelected{};
    bool mSplit{};
    bool mTunerInline{};
    unsigned mTunerWrites{};
    bool mRecallTuner{};
    bool mFailSplitReadback{};
    bool mFailTunerReadback{};
    bool mIgnoreVfoBSelect{};
    unsigned mMode{0x01U};
    unsigned mFilter{0x01U};
    unsigned mDataMode{0x00U};
    unsigned mDataFilter{0x00U};
    unsigned mDataInput{0x01U};
};

} // namespace radio_control_tests
