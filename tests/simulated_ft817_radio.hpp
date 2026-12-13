// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// A simulated FT-817 behind a SerialLink, for tests. It keeps the radio's own
// state (frequency, mode, transmit, split and the EEPROM bytes the menus live
// in) and answers each five-byte CAT block from that state, as the bench
// showed the real radio does (2026-11-29, 4800 baud):
//   01 and 07 answer 00; 08 and 88 answer 00, or F0 when the radio is already
//   in that state; 02 and 82 the same; 03 answers four BCD bytes and the mode;
//   F7 answers FF while receiving; BB answers the byte at the address and the
//   one after it.
// The 2026-12-13 bench session also observed 81 swapping VFOs with a delayed
// acknowledgment, and F7 bit 5 clear during simplex TX.
// Still modelled without the corresponding bench observation: F7 reads FF in
// receive whatever split is, and with split on the radio transmits on the other
// VFO with F7 bit 5 set. The split bit is trusted only in TX.
// A reply is queued only after its block is written, so the protocol's stale
// input drain cannot discard it.

#include "radio_control/serial_link.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace radio_control_tests
{

using radio_control::Result;
using radio_control::Status;
using radio_control::StatusCode;

class SimulatedFt817Radio final : public radio_control::SerialLink
{
public:
    SimulatedFt817Radio() noexcept
    {
        // The bench radio's settings of 2026-11-29 (4800 baud, TOT and APO off, DIG MIC 50, no
        // shifts, high power, HF antenna FRONT), with Menu 26 DIG MODE on USER-U as the DATA
        // jack needs. The bench radio itself held RTTY, which shifted its frequency by 2.12 kHz.
        mEeprom[0x64] = 0x05U;
        mEeprom[0x65] = 0x80U;
        mEeprom[0x6A] = 0x32U;
        mEeprom[0x7A] = 0x32U;
    }

    [[nodiscard]] Status open(const char* device, std::uint32_t baud) noexcept override
    {
        ++opens;
        baud_seen = baud;
        device_seen = device;
        mReady = true;
        return Status::success();
    }

    [[nodiscard]] bool is_open() const noexcept override { return mReady; }

    [[nodiscard]] Result<std::size_t> read_available(std::span<std::byte> output) noexcept override
    {
        if (mAckCountdown != 0U && --mAckCountdown == 0U)
        {
            mPending.push_back(static_cast<std::byte>(mDelayedAck));
        }
        const auto count = std::min(mPending.size(), output.size());
        std::copy_n(mPending.begin(), count, output.begin());
        mPending.erase(mPending.begin(), mPending.begin() + static_cast<std::ptrdiff_t>(count));
        return count;
    }

    [[nodiscard]] Status write_all(std::span<const std::byte> bytes) noexcept override
    {
        for (std::size_t offset = 0U; offset + 5U <= bytes.size(); offset += 5U)
        {
            if (mAckCountdown != 0U)
            {
                ++mIgnoredWhileRetuning; // still retuning: the bench radio drops the block
                continue;
            }
            answer(bytes.subspan(offset, 5U));
        }
        return Status::success();
    }

    [[nodiscard]] Status close_checked() noexcept override
    {
        mReady = false;
        return Status::success();
    }

    // What the radio is doing.
    [[nodiscard]] bool transmitting() const noexcept { return mTransmit; }
    [[nodiscard]] std::uint64_t frequency_hz() const noexcept { return mVfo[mSelected]; }
    [[nodiscard]] std::uint64_t vfo_hz(std::size_t vfo) const noexcept { return mVfo[vfo]; }
    [[nodiscard]] std::size_t selected_vfo() const noexcept { return mSelected; }
    // Where a transmission leaves: the other VFO while split.
    [[nodiscard]] std::uint64_t transmit_hz() const noexcept { return mVfo[mSplit ? 1U - mSelected : mSelected]; }
    [[nodiscard]] std::uint8_t mode() const noexcept { return mMode; }
    [[nodiscard]] bool split() const noexcept { return mSplit; }
    // Every opcode written, in order.
    [[nodiscard]] const std::vector<std::uint8_t>& opcodes() const noexcept { return mOpcodes; }
    [[nodiscard]] bool wrote(std::uint8_t opcode) const noexcept { return std::ranges::find(mOpcodes, opcode) != mOpcodes.end(); }
    void forget_opcodes() noexcept { mOpcodes.clear(); }

    // The operator's hands on the front panel.
    void set_front_panel_frequency(std::uint64_t hertz) noexcept { mVfo[mSelected] = hertz; }
    void set_vfo_frequencies(std::uint64_t first, std::uint64_t second) noexcept { mVfo = {first, second}; }
    void front_panel_swap() noexcept { mSelected = 1U - mSelected; }
    void front_panel_split(bool split) noexcept { mSplit = split; }
    // A=B: the selected VFO's frequency copied into the other.
    void front_panel_a_equals_b() noexcept { mVfo[1U - mSelected] = mVfo[mSelected]; }
    void front_panel_retune_other(std::uint64_t hertz) noexcept { mVfo[1U - mSelected] = hertz; }
    void set_front_panel_mode(std::uint8_t mode) noexcept { mMode = mode; }
    void set_keyed() noexcept { mTransmit = true; }
    void set_eeprom(std::uint16_t address, std::uint8_t value) noexcept { mEeprom[address] = value; }

    // Faults.
    void answer_nothing() noexcept { mSilent = true; }
    void answer_again() noexcept { mSilent = false; }
    // Borrow the test clock until the next status read while keyed. This models
    // time spent obtaining TX confirmation without a real serial wait.
    void delay_next_transmit_status(std::uint32_t& clock, std::uint32_t elapsed_ms) noexcept
    {
        mStatusClock = &clock;
        mStatusElapsed = elapsed_ms;
    }
    void lose_next_acknowledgment() noexcept { mLoseAcknowledgment = true; }
    void ignore_set_frequency() noexcept { mIgnoreSetFrequency = true; }
    void ignore_set_mode() noexcept { mIgnoreSetMode = true; }
    void ignore_ptt_on() noexcept { mIgnorePttOn = true; }
    void ignore_ptt_off() noexcept { mIgnorePttOff = true; }
    void obey_ptt_off() noexcept { mIgnorePttOff = false; }
    void ignore_split() noexcept { mIgnoreSplit = true; }
    // 02 and 82 refused: answered F0, the same answer as "already in that state",
    // and nothing changes.
    void refuse_split() noexcept { mRefuseSplit = true; }
    void accept_split() noexcept { mRefuseSplit = false; }
    // The next 81 is answered but the radio does not swap (a lost toggle).
    void lose_next_swap() noexcept { mLoseSwapIn = 1U; }
    // The next `count` 81s in a row are answered but not obeyed.
    void lose_next_swaps(unsigned count) noexcept { mLoseSwapCount = count; }
    // A byte already waiting on the line when the protocol starts.
    // How many 2 ms polls the radio takes to acknowledge a retune (95 = 190 ms, as measured).
    void set_retune_delay_polls(unsigned polls) noexcept { mRetuneDelayPolls = polls; }
    void inject_stale_byte(std::uint8_t value) noexcept { mPending.push_back(static_cast<std::byte>(value)); }
    // Blocks written while the radio was still retuning, which it never saw.
    [[nodiscard]] unsigned ignored_while_retuning() const noexcept { return mIgnoredWhileRetuning; }

    std::size_t opens{};
    std::uint32_t baud_seen{};
    const char* device_seen{};

private:
    void queue(std::uint8_t value) { mPending.push_back(static_cast<std::byte>(value)); }

    // The ack comes `delay_polls` reads later: the real radio acknowledges a frequency change only after it has retuned (about 190 ms on the bench).
    void acknowledge(bool accepted, unsigned delay_polls = 0U)
    {
        if (mLoseAcknowledgment)
        {
            mLoseAcknowledgment = false;
            return;
        }
        const std::uint8_t value = accepted ? 0x00U : 0xF0U;
        if (delay_polls == 0U)
        {
            queue(value);
            return;
        }
        mDelayedAck = value;
        mAckCountdown = delay_polls;
    }

    // BCD, 10 Hz units, most significant pair first.
    void queue_frequency()
    {
        auto value = mVfo[mSelected] / 10U;
        std::array<std::uint8_t, 4U> bcd{};
        for (std::size_t index = bcd.size(); index > 0U; --index)
        {
            const auto pair = static_cast<unsigned>(value % 100U);
            value /= 100U;
            bcd[index - 1U] = static_cast<std::uint8_t>(((pair / 10U) << 4U) | (pair % 10U));
        }
        for (const auto byte : bcd)
        {
            queue(byte);
        }
    }

    [[nodiscard]] static std::uint64_t decode_frequency(std::span<const std::byte> bcd)
    {
        std::uint64_t value = 0U;
        for (const auto byte : bcd)
        {
            const auto pair = std::to_integer<unsigned>(byte);
            value = value * 100U + (pair >> 4U) * 10U + (pair & 0x0FU);
        }
        return value * 10U;
    }

    void answer(std::span<const std::byte> block)
    {
        const auto opcode = std::to_integer<std::uint8_t>(block[4]);
        mOpcodes.push_back(opcode);

        if (mSilent)
        {
            return;
        }

        switch (opcode)
        {
        case 0x01U:
            if (!mIgnoreSetFrequency)
            {
                mVfo[mSelected] = decode_frequency(block.first(4U));
            }
            acknowledge(true, mRetuneDelayPolls);
            break;
        case 0x03U:
            queue_frequency();
            queue(mMode);
            break;
        case 0x07U:
            if (!mIgnoreSetMode)
            {
                mMode = std::to_integer<std::uint8_t>(block[0]);
            }
            acknowledge(true);
            break;
        case 0x08U:
        {
            const bool already = mTransmit;
            if (!mIgnorePttOn)
            {
                mTransmit = true;
            }
            acknowledge(!already);
            break;
        }
        case 0x88U:
        {
            const bool already = !mTransmit;
            if (!mIgnorePttOff)
            {
                mTransmit = false;
            }
            acknowledge(!already);
            break;
        }
        case 0x02U:
        {
            if (mRefuseSplit)
            {
                acknowledge(false);
                break;
            }
            const bool already = mSplit;
            if (!mIgnoreSplit)
            {
                mSplit = true;
            }
            acknowledge(!already);
            break;
        }
        case 0x82U:
        {
            if (mRefuseSplit)
            {
                acknowledge(false);
                break;
            }
            const bool already = !mSplit;
            if (!mIgnoreSplit)
            {
                mSplit = false;
            }
            acknowledge(!already);
            break;
        }
        case 0x81U:
            if (mLoseSwapIn != 0U && --mLoseSwapIn == 0U)
            {
                // lost
            }
            else if (mLoseSwapCount != 0U)
            {
                --mLoseSwapCount; // lost
            }
            else
            {
                mSelected = 1U - mSelected;
            }
            acknowledge(true, mRetuneDelayPolls); // the toggle retunes, so it acknowledges as late as 01 does
            break;
        case 0xF7U:
            if (mTransmit && mStatusClock != nullptr)
            {
                *mStatusClock += mStatusElapsed;
                mStatusClock = nullptr;
            }
            // FF while receiving. In TX bit 7 is 0 and bit 5 is 1 while split is on; the rest read 1.
            queue(mTransmit ? static_cast<std::uint8_t>(0x5FU | (mSplit ? 0x20U : 0x00U)) : 0xFFU);
            break;
        case 0xBBU:
        {
            const auto address = static_cast<std::size_t>((std::to_integer<unsigned>(block[0]) << 8U) | std::to_integer<unsigned>(block[1]));
            queue(mEeprom[address % mEeprom.size()]);
            queue(mEeprom[(address + 1U) % mEeprom.size()]);
            break;
        }
        default:
            queue(0xF0U);
            break;
        }
    }

    bool mReady{};
    std::uint32_t* mStatusClock{};
    std::uint32_t mStatusElapsed{};
    bool mTransmit{};
    bool mSplit{};
    bool mSilent{};
    bool mLoseAcknowledgment{};
    bool mIgnoreSetFrequency{};
    bool mIgnoreSetMode{};
    bool mIgnorePttOn{};
    bool mIgnorePttOff{};
    bool mIgnoreSplit{};
    unsigned mLoseSwapIn{};
    unsigned mLoseSwapCount{};
    bool mRefuseSplit{};
    unsigned mRetuneDelayPolls{95U};
    unsigned mAckCountdown{};
    unsigned mIgnoredWhileRetuning{};
    std::uint8_t mDelayedAck{};
    std::array<std::uint64_t, 2U> mVfo{7184530U, 14070000U};
    std::size_t mSelected{};
    std::uint8_t mMode{0x00U}; // LSB, as the bench radio was
    std::array<std::uint8_t, 0x100U> mEeprom{};
    std::vector<std::byte> mPending{};
    std::vector<std::uint8_t> mOpcodes{};
};

} // namespace radio_control_tests
