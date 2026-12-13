// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// What a station asks of any radio, whatever its brand or protocol.
//
// Each brand implements Radio: Icom CI-V (icom/icom_civ.hpp) first; Yaesu
// CAT, Kenwood, Flex and others later. The station code in each application
// (modem-terminal, the modem firmware) talks only to this interface, so a new
// brand needs no station change. Configuration is brand-specific and stays on
// the implementation (IcomCiv::configure).
//
// Every call is synchronous and has a bounded deadline. One control thread
// owns a Radio; never call it from an audio callback. Calls that change the
// radio READ BACK what they set wherever the radio allows it: a lost
// acknowledgment must never pass for a tuned, keyed or released radio.

#include "radio_control/status.hpp"

#include <chrono>
#include <cstdint>

namespace radio_control
{

enum class RadioControlState : std::uint8_t
{
    disabled,     // radio control off (manual or VOX keying)
    disconnected, // configured; the link opens on the first transaction
    preparing,    // setting up the data path before keying
    transmitting, // the radio reports TX
    restoring,    // returning to RX and restoring the data settings
    receive,      // the radio reports RX
    fault,        // an operation failed; unkey before retrying
    unknown,      // the radio's state is not known: inhibit TX physically
};

// What a radio can do beyond keying and tuning. A station uses a feature only
// when the radio has it.
struct Capabilities
{
    bool antenna_tuner{};   // set_tuner() switches an internal tuner in or out of line
    bool split{};           // set_split() and confirm_split()
    bool vfo_select{};      // select_vfo()
    bool vfo_readback{};    // the radio reports which VFO is selected (CI-V does not)
    bool vfo_swap{};        // swap_vfo(): exchange the selected VFO for the other, unlabelled
};

class Radio
{
public:
    // Settle after the radio confirms TX, before the first audio sample.
    static constexpr std::chrono::milliseconds normal_transmit_settle{100};

    Radio(const Radio&) = delete;
    Radio& operator=(const Radio&) = delete;
    Radio(Radio&&) = delete;
    Radio& operator=(Radio&&) = delete;

    [[nodiscard]] virtual Capabilities capabilities() const noexcept = 0;

    // Sends TX OFF unconditionally and confirms RX by read-back, for START-UP
    // and every reconnection: it releases a radio left keyed by an earlier run,
    // which no state held here can know about.
    [[nodiscard]] virtual Status force_unkey() noexcept = 0;
    // Prepares the data path, keys and confirms TX; refused unless the radio
    // confirms idle RX first. Then waits `settle`; a caller that owns its own
    // cancelable wait passes zero. Negative durations and durations at or above
    // the driver's software TX limit are invalid_argument, before any I/O.
    // The settle must also fit in the remaining keyed interval. If confirming
    // TX consumed that budget, recovery unkeys and reports timeout; it never
    // restarts the TX deadline. A late wake likewise unkeys before returning.
    [[nodiscard]] virtual Status key(std::chrono::milliseconds settle = normal_transmit_settle) noexcept = 0;
    // Idempotent, retryable after failure. Never claims RX on a missing reply.
    [[nodiscard]] virtual Status unkey() noexcept = 0;
    // True once a transmission has outlasted the software TX limit; the owner
    // must unkey.
    [[nodiscard]] virtual bool transmit_expired() const noexcept = 0;
    [[nodiscard]] virtual RadioControlState state() const noexcept = 0;

    // Sets the active VFO's frequency and reads it back. Refused while a
    // transmission may be in progress.
    [[nodiscard]] virtual Status set_frequency(std::uint64_t hertz) noexcept = 0;
    [[nodiscard]] virtual Status read_frequency(std::uint64_t& hertz) noexcept = 0;
    // Sets USB with the widest filter and reads it back. A band change can
    // recall a remembered mode, so every channel change sets it.
    [[nodiscard]] virtual Status set_upper_sideband() noexcept = 0;
    // Switches an internal antenna tuner in or out of line, read back. There is
    // deliberately no "start tuning": a tune cycle transmits.
    [[nodiscard]] virtual Status set_tuner(bool in_line) noexcept = 0;
    // Selects VFO A or B. Where the radio has no read-back (Capabilities::
    // vfo_readback false) the caller confirms by effect with read_frequency().
    [[nodiscard]] virtual Status select_vfo(bool vfo_b) noexcept = 0;
    // Selects the other VFO, for a radio whose VFO control is a toggle: which one
    // is A and which is B is not known, and the radio reports nothing. The caller
    // confirms the swap by effect, from two different known frequencies, and never
    // repeats a swap whose outcome it could not confirm.
    [[nodiscard]] virtual Status swap_vfo() noexcept = 0;
    // Splits TX from RX or joins them, read back: this decides which frequency
    // the next transmission leaves on.
    [[nodiscard]] virtual Status set_split(bool split) noexcept = 0;
    [[nodiscard]] virtual Status confirm_split(bool split) noexcept = 0;
    // Checks the radio reports idle RX before a TX-path change; sends nothing
    // that changes it.
    [[nodiscard]] virtual Status confirm_idle_receive() noexcept = 0;

protected:
    Radio() noexcept = default;
    ~Radio() = default;
};

} // namespace radio_control
