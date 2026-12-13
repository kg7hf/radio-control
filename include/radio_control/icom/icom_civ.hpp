// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// Icom CI-V: the Radio for the IC-9100 (7C radio / E0 controller).
//
// Moved from modem-terminal's shared/radio (icom_civ.*, at ab01ecb) so the
// modem firmware and modem-terminal share one copy. Unchanged except that
// time comes from the injected Clock, the link is the brand-neutral
// SerialLink, results use this library's Status, and it implements Radio.

#include "radio_control/clock.hpp"
#include "radio_control/radio.hpp"
#include "radio_control/serial_link.hpp"
#include "radio_control/status.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace radio_control
{

struct IcomCivConfiguration
{
    bool enabled{false};
    std::array<char, 32U> port{{'C', 'O', 'M', '4'}};
    std::uint32_t baud{19200U};
    // CI-V addresses: the radio's (the IC-9100's default 7C; each Icom model
    // has its own, and the radio's menu can change it) and this controller's.
    // Neither may be a frame byte (FE, FD), and they must differ.
    std::uint8_t radio_address{0x7CU};
    std::uint8_t controller_address{0xE0U};
};

// One control-thread owner; never call from the audio callback. Each
// transaction has a bounded response deadline. The injected serial link and
// clock outlive this object: the destructor still issues a best-effort unkey
// through them, and the explicit checked unkey - not that ignored best effort
// - remains the release boundary.
class IcomCiv final : public Radio
{
public:
    IcomCiv(SerialLink& serial, Clock& clock) noexcept : mSerial{serial}, mClock{clock} {}
    ~IcomCiv() noexcept;
    IcomCiv(const IcomCiv&) = delete;
    IcomCiv& operator=(const IcomCiv&) = delete;

    [[nodiscard]] Status configure(const IcomCivConfiguration& configuration) noexcept;

    // Tuner, split and VFO select; CI-V has no VFO read-back.
    [[nodiscard]] Capabilities capabilities() const noexcept override;

    [[nodiscard]] Status key(std::chrono::milliseconds settle = normal_transmit_settle) noexcept override;
    // Idempotent, retryable after failure. Never claims RX on a missing reply.
    [[nodiscard]] Status unkey() noexcept override;
    // Sets the operating frequency (CI-V 05, BCD) and READS IT BACK, so a lost
    // acknowledgment cannot be mistaken for a tuned radio. Refused while a transmission
    // may be in progress: retuning a keyed transmitter moves energy to another frequency.
    // 1.8 MHz to 54 MHz, the HF/6 m range this radio covers through this path.
    [[nodiscard]] Status set_frequency(std::uint64_t hertz) noexcept override;
    // Sets USB (CI-V 06), read back. A band change recalls that band's REMEMBERED mode on
    // this radio, so a retune alone can land on LSB - observed on 18.106 - and ALE on LSB
    // puts the tone set in mirror image. Frequency without mode is not a channel change.
    [[nodiscard]] Status set_upper_sideband() noexcept override;
    // Switches the automatic antenna tuner IN or OUT of line (CI-V 1C 01), read back.
    //
    // ONLY the two state values, 00 off and 01 on. The third value this sub-command takes,
    // 02 START TUNING, IS NOT SENT FROM ANYWHERE and must not be added here: a tune cycle
    // needs RF to tune against, so it TRANSMITS, and a transmission must come from the
    // station's own transmit path where it is armed, keyed, watchdogged and logged - never
    // as a side effect of a tuner call.
    //
    // Why a scanning station wants it: the tuner setting is remembered per band, so a scan
    // crossing bands switches the tuner in and out on every retune (observed by the station
    // owner, 2026-11-20). Out of line while receiving, in line before transmitting.
    //
    // Refused while a transmission may be in progress, like the mode: switching an antenna
    // tuner under power is how relays get welded.
    [[nodiscard]] Status set_tuner(bool in_line) noexcept override;
    // Reads the ACTIVE VFO's frequency (CI-V 03). Public because a caller that has just
    // selected a VFO has no other way to tell which one it got: 07 is not read-backable.
    [[nodiscard]] Status read_frequency(std::uint64_t& hertz) noexcept override;
    // Selects VFO A or VFO B (CI-V 07 00 / 07 01).
    //
    // UNCONFIRMABLE BY QUERY: this radio offers no "which VFO is selected" read-back, so
    // unlike every other call here this one cannot verify itself. A caller that depends on
    // having got the VFO it asked for must confirm by EFFECT - read_frequency() and compare
    // against what each VFO is known to hold. Taking a lost acknowledgment for success here
    // means retuning the transmit VFO while believing you are tuning the receive one.
    [[nodiscard]] Status select_vfo(bool vfo_b) noexcept override;
    // Unavailable: CI-V selects A or B by name (select_vfo), so a station never swaps.
    [[nodiscard]] Status swap_vfo() noexcept override;
    // Splits transmit from receive, or joins them again (CI-V 0F 00 / 0F 01), read back.
    //
    // A scanning station parks the transmit VFO and scans the receive one, so the transmit
    // band-pass filters are not switched on every step; it then turns split OFF to transmit,
    // which leaves the active (scanned) VFO as the transmit frequency. So this call decides
    // WHICH FREQUENCY THE NEXT TRANSMISSION LEAVES ON, and the read-back is not optional.
    [[nodiscard]] Status set_split(bool split) noexcept override;
    [[nodiscard]] Status confirm_split(bool split) noexcept override;
    // Check the radio before changing a TX-path setting; does not send TX OFF.
    [[nodiscard]] Status confirm_idle_receive() noexcept override;
    // Sends TX OFF unconditionally and confirms RX by read-back, for START-UP.
    //
    // unkey() deliberately short-circuits when this object has nothing to undo, which is
    // always true of a fresh one - so it cannot release a radio left keyed by a previous run
    // that was killed. This can: it asks the radio its state rather than its own.
    // Also the first transaction, so it proves the port opens before anything is transmitted.
    [[nodiscard]] Status force_unkey() noexcept override;
    [[nodiscard]] bool transmit_expired() const noexcept override;
    [[nodiscard]] RadioControlState state() const noexcept override;

private:
    [[nodiscard]] Result<std::size_t> exchange(std::span<const std::byte> command, std::span<std::byte> reply, bool acknowledgment) noexcept;
    // Opens the port if it is not already open. Every transaction needs this, not just the
    // first key(): set_frequency() can be the first thing a caller does.
    [[nodiscard]] Status ensure_open() noexcept;
    [[nodiscard]] Status write_command(std::span<const std::byte> command) noexcept;
    [[nodiscard]] Status fail_key(Status failure) noexcept;

    SerialLink& mSerial;
    Clock& mClock;
    IcomCivConfiguration mConfiguration{};
    std::atomic<RadioControlState> mState{RadioControlState::disabled};
    std::array<std::byte, 2U> mSavedDataMode{};
    std::byte mSavedDataInput{};
    bool mSettingsChanged{};
    bool mMayBeTransmitting{};
    std::uint32_t mKeyedAt{};
};

} // namespace radio_control
