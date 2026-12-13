// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// A station's radio steps around scanning and keying
// (include/radio_control/channel_control.hpp), moved from modem-terminal's
// modules/radio/icom/icom_radio_module.cpp at 1ebbdd7: prepare_scan_on_worker,
// confirm_scan_dial_on_worker, prepare_key_on_worker, bypass_tuner_on_worker,
// restore_scan_receive_on_worker, end_scan_on_worker, recover_receive_on_worker
// and the policy part of tune_on_worker.

#include "radio_control/channel_control.hpp"

namespace radio_control
{

ChannelControl::ChannelControl(Radio& radio, const ChannelControlConfiguration configuration) noexcept
    : mRadio{radio}, mUseTuner{configuration.use_tuner && radio.capabilities().antenna_tuner}
{
}

Status ChannelControl::bypass_tuner() noexcept
{
    const auto bypassed = mRadio.set_tuner(false);
    mTunerMayBeInline = !bypassed.is_ok();
    return bypassed;
}

Status ChannelControl::prepare_scan(const std::uint64_t park_hz) noexcept
{
    if (mScan)
    {
        return {StatusCode::invalid_configuration, "End the current ALE Radio scan policy first"};
    }
    const Capabilities capabilities = mRadio.capabilities();
    if (park_hz != 0U && (!capabilities.split || (!capabilities.vfo_select && !capabilities.vfo_swap)))
    {
        return {StatusCode::invalid_configuration, "This radio cannot park a TX VFO: no split or VFO select"};
    }
    // A radio that names its VFOs scans on A with B parked; a radio that can only
    // swap them scans on whichever VFO establish_swapped_roles() confirms.
    const bool swapped_roles = park_hz != 0U && !capabilities.vfo_select;
    if (const auto rx = mRadio.confirm_idle_receive(); !rx.is_ok())
    {
        return rx;
    }
    // An acknowledgment can be lost after a write took effect. Record the
    // cleanup obligation before changing any state.
    mScan = ScanPolicy{.park_hz = park_hz, .swapped_roles = swapped_roles};
    if (capabilities.split)
    {
        if (const auto simplex = mRadio.set_split(false); !simplex.is_ok())
        {
            return simplex;
        }
    }
    if (mUseTuner)
    {
        if (const auto bypassed = bypass_tuner(); !bypassed.is_ok())
        {
            return bypassed;
        }
    }
    if (swapped_roles)
    {
        if (const auto established = establish_swapped_roles(); !established.is_ok())
        {
            return established;
        }
        if (const auto split = mRadio.set_split(true); !split.is_ok())
        {
            return split;
        }
    }
    else if (park_hz != 0U)
    {
        if (const auto selected = mRadio.select_vfo(false); !selected.is_ok())
        {
            return selected;
        }
        std::uint64_t original_a{};
        if (const auto read = mRadio.read_frequency(original_a); !read.is_ok())
        {
            return read;
        }
        if (original_a == park_hz)
        {
            return {StatusCode::invalid_argument, "VFO A already reads the VFO B park frequency"};
        }
        if (const auto selected = mRadio.select_vfo(true); !selected.is_ok())
        {
            return selected;
        }
        if (const auto parked = mRadio.set_frequency(park_hz); !parked.is_ok())
        {
            return parked;
        }
        if (const auto selected = mRadio.select_vfo(false); !selected.is_ok())
        {
            return selected;
        }
        mScan->dial_hz = original_a;
        if (const auto witnessed = confirm_scan_dial(); !witnessed.is_ok())
        {
            return witnessed;
        }
        if (const auto split = mRadio.set_split(true); !split.is_ok())
        {
            return split;
        }
    }
    mScan->prepared = true;
    return Status::success();
}

Status ChannelControl::swap_to(const std::uint64_t expected_hz) noexcept
{
    if (const auto swapped = mRadio.swap_vfo(); !swapped.is_ok())
    {
        return swapped;
    }
    std::uint64_t active{};
    if (const auto read = mRadio.read_frequency(active); !read.is_ok())
    {
        return read;
    }
    // The swap reports nothing; it is confirmed only by the VFO now selected
    // reading what the other one was known to hold. On a mismatch the selection
    // is unknown, so nothing is retried here: the scan is ended and established
    // again from the frequencies the radio then reports.
    if (active != expected_hz)
    {
        return {StatusCode::invalid_argument, "Cannot confirm the VFO swap by its frequency"};
    }
    return Status::success();
}

Status ChannelControl::establish_swapped_roles() noexcept
{
    // Which VFO is selected is not known and cannot be read: the roles are the
    // scanning VFO, holding the dial, and the other VFO, holding the park. They
    // are established from what the radio reports, never from what was sent.
    const std::uint64_t park_hz = mScan->park_hz;
    std::uint64_t dial_hz{};
    if (const auto read = mRadio.read_frequency(dial_hz); !read.is_ok())
    {
        return read;
    }
    if (dial_hz == park_hz)
    {
        // The selected VFO already holds the park, so it becomes the parked one,
        // and the swap is confirmed by the other VFO reading anything else.
        if (const auto swapped = mRadio.swap_vfo(); !swapped.is_ok())
        {
            return swapped;
        }
        if (const auto read = mRadio.read_frequency(dial_hz); !read.is_ok())
        {
            return read;
        }
        if (dial_hz == park_hz)
        {
            // Both VFOs on the park, or the swap was lost: indistinguishable.
            return {StatusCode::invalid_argument, "Both VFOs read the park frequency (or the swap was lost); tune one away"};
        }
    }

    // The selected VFO holds the dial: park the other one.
    if (const auto parked = park_other(dial_hz); !parked.is_ok())
    {
        return parked;
    }
    mScan->dial_hz = dial_hz;
    return Status::success();
}

Status ChannelControl::park_other(const std::uint64_t dial_hz) noexcept
{
    // Entered with the selected VFO reading the dial (and split off). The other VFO
    // is reached by a swap, and a write goes only where the selection is proven:
    // on a VFO reading neither the dial nor the park (so certainly the other one),
    // or where both VFOs read the dial (so either may take the park).
    const std::uint64_t park_hz = mScan->park_hz;
    std::uint64_t other{};
    if (const auto swapped = mRadio.swap_vfo(); !swapped.is_ok())
    {
        return swapped;
    }
    if (const auto read = mRadio.read_frequency(other); !read.is_ok())
    {
        return read;
    }
    if (other == park_hz)
    {
        return swap_to(dial_hz); // already parked
    }
    if (other == dial_hz)
    {
        // Both VFOs hold the dial (equal from the start, or after a front-panel A=B), or
        // the swap was lost. One more swap tells them apart: after a lost swap it
        // reaches the other VFO, which then reads something else.
        if (const auto swapped = mRadio.swap_vfo(); !swapped.is_ok())
        {
            return swapped;
        }
        if (const auto read = mRadio.read_frequency(other); !read.is_ok())
        {
            return read;
        }
        if (other == park_hz)
        {
            return swap_to(dial_hz); // the first swap was lost; already parked
        }
        if (other == dial_hz)
        {
            // Both VFOs hold the dial, so the park may go to either. (Two lost swaps
            // in a row would put it on the scanning VFO; the round trip finds that.)
            if (const auto parked = mRadio.set_frequency(park_hz); !parked.is_ok())
            {
                return parked;
            }
            if (const auto back = swap_to(dial_hz); !back.is_ok())
            {
                return back;
            }
            if (const auto proven = swap_to(park_hz); !proven.is_ok())
            {
                return proven;
            }
            return swap_to(dial_hz);
        }
    }
    // The selected VFO reads neither the dial nor the park, so it is the other one:
    // park it, and prove the way back by the dial.
    if (const auto parked = mRadio.set_frequency(park_hz); !parked.is_ok())
    {
        return parked;
    }
    return swap_to(dial_hz);
}

Status ChannelControl::confirm_scan_dial() noexcept
{
    std::uint64_t active{};
    if (const auto read = mRadio.read_frequency(active); !read.is_ok())
    {
        return read;
    }
    // CI-V acknowledges VFO selection without reporting the selected VFO.
    // The two different, known frequencies let us detect a wrong selection.
    if (active == mScan->park_hz || active != mScan->dial_hz)
    {
        return {StatusCode::invalid_argument, "Cannot confirm the scanning VFO by its frequency"};
    }
    return Status::success();
}

Status ChannelControl::prepare_key(const std::uint64_t hertz) noexcept
{
    if (const auto rx = mRadio.confirm_idle_receive(); !rx.is_ok())
    {
        return rx;
    }
    // Even without a configured park, the front panel may have left split on.
    if (mRadio.capabilities().split)
    {
        if (const auto simplex = mRadio.set_split(false); !simplex.is_ok())
        {
            return simplex;
        }
    }
    if (mScan && mScan->park_hz != 0U && !mScan->swapped_roles)
    {
        if (const auto selected = mRadio.select_vfo(false); !selected.is_ok())
        {
            return selected;
        }
    }
    // With swapped roles there is no selection to make: the scanning VFO is the
    // one that reads the dial. The other VFO is not checked: with split off it
    // takes no part in the transmission.
    if (mScan && mScan->swapped_roles)
    {
        if (const auto witnessed = confirm_scan_dial(); !witnessed.is_ok())
        {
            return witnessed;
        }
    }
    std::uint64_t active_hz{};
    if (const auto read = mRadio.read_frequency(active_hz); !read.is_ok())
    {
        return read;
    }
    if (active_hz != hertz)
    {
        return {StatusCode::invalid_argument, "Radio is not on the channel the key named; not keyed"};
    }
    if (!mUseTuner)
    {
        return Status::success();
    }
    // A failed acknowledgment can still leave the tuner in line.
    mTunerMayBeInline = true;
    return mRadio.set_tuner(true);
}

Status ChannelControl::restore_scan_receive() noexcept
{
    if (!mScan && !mTunerMayBeInline)
    {
        return Status::success();
    }
    if (mScan && !mScan->prepared)
    {
        return {StatusCode::unavailable, "End the unsettled ALE Radio scan policy"};
    }
    if (const auto rx = mRadio.confirm_idle_receive(); !rx.is_ok())
    {
        return rx;
    }
    if (mTunerMayBeInline)
    {
        if (const auto bypassed = bypass_tuner(); !bypassed.is_ok())
        {
            return bypassed;
        }
    }
    if (!mScan || mScan->park_hz == 0U)
    {
        return Status::success();
    }
    if (const auto witnessed = confirm_scan_dial(); !witnessed.is_ok())
    {
        return witnessed;
    }
    return mRadio.set_split(true);
}

Status ChannelControl::end_scan(const bool uncertain) noexcept
{
    if (const auto recovered = recover_receive(uncertain); !recovered.is_ok())
    {
        return recovered;
    }
    if (!mScan && !mTunerMayBeInline)
    {
        return Status::success();
    }
    if (const auto rx = mRadio.confirm_idle_receive(); !rx.is_ok())
    {
        return rx;
    }
    if (mScan && mRadio.capabilities().split)
    {
        if (const auto simplex = mRadio.set_split(false); !simplex.is_ok())
        {
            return simplex;
        }
    }
    if (mUseTuner)
    {
        if (const auto bypassed = bypass_tuner(); !bypassed.is_ok())
        {
            return bypassed;
        }
    }
    mScan.reset();
    return Status::success();
}

Status ChannelControl::tune(const std::uint64_t hertz) noexcept
{
    if (mScan)
    {
        if (!mScan->prepared)
        {
            return {StatusCode::unavailable, "End the unsettled ALE Radio scan policy"};
        }
        if (const auto rx = mRadio.confirm_idle_receive(); !rx.is_ok())
        {
            return rx;
        }
        if (mScan->park_hz != 0U)
        {
            if (hertz == mScan->park_hz)
            {
                return {StatusCode::invalid_argument, "A scan channel cannot be the VFO B park frequency"};
            }
            if (!mScan->swapped_roles)
            {
                if (const auto selected = mRadio.select_vfo(false); !selected.is_ok())
                {
                    return selected;
                }
            }
            // A front-panel swap or a retune of the scanning VFO shows here as the
            // wrong frequency.
            if (const auto witnessed = confirm_scan_dial(); !witnessed.is_ok())
            {
                return witnessed;
            }
            if (const auto split = mRadio.confirm_split(true); !split.is_ok())
            {
                return split;
            }
        }
    }

    // Frequency change with its own exact read-back.
    if (const Status tuned = mRadio.set_frequency(hertz); !tuned.is_ok())
    {
        return tuned;
    }

    // USB confirmation: a band change recalls that band's remembered mode, so
    // frequency without mode is not a channel change.
    if (const Status mode = mRadio.set_upper_sideband(); !mode.is_ok())
    {
        return mode;
    }

    if (mScan && mUseTuner)
    {
        // The IC-9100 recalls tuner state by band. Check the band just tuned.
        if (const auto bypassed = bypass_tuner(); !bypassed.is_ok())
        {
            return bypassed;
        }
    }

    // Final exact read-back: the mode change must not have moved the channel.
    std::uint64_t readback = 0U;

    if (const Status read = mRadio.read_frequency(readback); !read.is_ok())
    {
        return read;
    }

    if (readback != hertz)
    {
        return {StatusCode::io_error, "CI-V final readback is not the admitted frequency"};
    }

    if (mScan)
    {
        mScan->dial_hz = hertz;
    }
    return Status::success();
}

Status ChannelControl::recover_receive(const bool uncertain) noexcept
{
    // When protocol I/O left the radio state uncertain, only the radio itself
    // can answer: the unconditional TX-OFF plus read-back comes first.
    if (uncertain)
    {
        if (const Status forced = mRadio.force_unkey(); !forced.is_ok())
        {
            return forced;
        }
    }

    // Owned restoration follows; it may return without I/O when its internal
    // flags are clear.
    return mRadio.unkey();
}

} // namespace radio_control
