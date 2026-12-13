// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// A station's radio steps around scanning and keying, for any Radio.
//
// Moved from modem-terminal's IcomRadioModule (modules/radio/icom, at
// 1ebbdd7), where they ran on its serial worker, so the modem firmware takes
// the same steps. The steps, their order and their messages are unchanged;
// they are written only in terms of Radio, so they serve any brand that has
// the capabilities they use.
//
//   prepare_scan  before a scan: split off, tuner out, and with a park
//                 frequency, VFO B parked there and the scan on VFO A
//                 (confirmed by its frequency), split on
//   tune          one scan or held channel: VFO A confirmed, the frequency
//                 and USB with read-back, the tuner out on this band
//   prepare_key   before Radio::key: split off, VFO A, the radio confirmed on
//                 the channel being keyed, the tuner in line
//   restore_scan_receive
//                 after the unkey: the tuner out, VFO A confirmed, split on
//   end_scan      the checked end: receive recovered, split off, tuner out
//
// A radio that cannot name its VFOs (Capabilities::vfo_swap without
// vfo_select, the FT-817) parks by logical roles instead of A and B: the
// scanning VFO and the other one. prepare_scan establishes them from an
// unknown selection by frequency (the selected VFO's dial, the park written to
// the other, then a swap round trip that must read dial, park, dial), and every
// later step checks the selected VFO against the last scanning frequency. A
// different frequency stops the next tune or key; equal-frequency VFOs cannot
// be distinguished by this witness. The parked VFO is
// set once, in prepare_scan, and not checked again: reading it means selecting
// it, which retunes the receiver, and it takes no part in a transmission, which
// prepare_key makes only with split off (confirmed) and the scanning VFO on the
// channel. A front-panel A=B or retune of it leaves it on some other fixed
// frequency; the intended filter-relay benefit needs hardware testing. Every swap is
// confirmed by the frequency read after it. The only repeated swap is in
// prepare_scan: a second one tells a lost swap from both VFOs on the dial before
// anything is written. Otherwise a swap that does not confirm fails the step,
// and the scan is ended and prepared again from what the radio then reports.
// Nothing claims which VFO is physically A.
//
// The radio transmits on the receive channel: with a park, split is off for
// the transmission and back on after it, so the transmit band-pass filters
// are not switched on every scan step.
//
// One control thread owns this object and its Radio; every call is bounded
// by the Radio's own deadlines. Threads, cancellation, budgets and how
// results are reported stay with the application.

#include "radio_control/radio.hpp"
#include "radio_control/status.hpp"

#include <cstdint>
#include <optional>

namespace radio_control
{

struct ChannelControlConfiguration
{
    // Switch the radio's antenna tuner: out of line for receive (a scan
    // crossing bands would otherwise follow each band's remembered setting),
    // in line for transmit. Needs Capabilities::antenna_tuner.
    bool use_tuner{};
};

class ChannelControl final
{
public:
    ChannelControl(Radio& radio, ChannelControlConfiguration configuration) noexcept;
    ChannelControl(const ChannelControl&) = delete;
    ChannelControl& operator=(const ChannelControl&) = delete;
    ChannelControl(ChannelControl&&) = delete;
    ChannelControl& operator=(ChannelControl&&) = delete;
    ~ChannelControl() = default;

    // Starts a scan policy. park_hz 0: no park, the radio stays simplex. A
    // park needs Capabilities::split and vfo_select or vfo_swap. Refused while a policy
    // is in place: end_scan() first.
    [[nodiscard]] Status prepare_scan(std::uint64_t park_hz) noexcept;
    // Tunes a channel with USB, confirmed by an exact final read-back.
    [[nodiscard]] Status tune(std::uint64_t hertz) noexcept;
    // Before Radio::key on `hertz`, the channel last tuned. On success the
    // radio is simplex on that channel with the tuner in line (if used).
    [[nodiscard]] Status prepare_key(std::uint64_t hertz) noexcept;
    // After the unkey: back to the scan's receive arrangement.
    [[nodiscard]] Status restore_scan_receive() noexcept;
    // The checked end of a scan policy, or of a key without one.
    [[nodiscard]] Status end_scan(bool uncertain) noexcept;
    // Checked RX recovery: when protocol I/O left the state uncertain, first
    // the unconditional TX-OFF with read-back, then the owned unkey for
    // restoration, which may return without I/O.
    [[nodiscard]] Status recover_receive(bool uncertain) noexcept;

    // A scan policy is in place (prepared or not yet), so a later failure
    // must go through end_scan().
    [[nodiscard]] bool scanning() const noexcept { return mScan.has_value(); }
    // The tuner may still be in line after a key: a checked bypass is owed.
    [[nodiscard]] bool tuner_may_be_inline() const noexcept { return mTunerMayBeInline; }
    [[nodiscard]] std::uint64_t park_hz() const noexcept { return mScan ? mScan->park_hz : 0U; }

private:
    struct ScanPolicy
    {
        std::uint64_t park_hz{};
        std::uint64_t dial_hz{}; // Last confirmed frequency of the scanning VFO when the other is parked.
        bool swapped_roles{};    // The radio only swaps VFOs: the roles are logical, not A and B.
        bool prepared{};
    };

    // Swaps VFO and confirms the swap by the selected VFO now reading expected_hz.
    [[nodiscard]] Status swap_to(std::uint64_t expected_hz) noexcept;
    // From an unknown selection: the selected VFO holds the dial, the other the
    // park, proven by a confirmed swap round trip.
    [[nodiscard]] Status establish_swapped_roles() noexcept;
    // With split off and the selected VFO on dial_hz: the other VFO holds the
    // park, written only where the selection is proven, and the selection ends
    // on the dial again. At most five swaps and one write.
    [[nodiscard]] Status park_other(std::uint64_t dial_hz) noexcept;
    [[nodiscard]] Status confirm_scan_dial() noexcept;
    [[nodiscard]] Status bypass_tuner() noexcept;

    Radio& mRadio;
    bool mUseTuner{};
    std::optional<ScanPolicy> mScan{}; // Retained until checked cleanup.
    bool mTunerMayBeInline{};          // A checked bypass is owed after an attempted key.
};

} // namespace radio_control
