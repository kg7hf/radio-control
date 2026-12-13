// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Icom CI-V protocol owner (include/radio_control/icom/icom_civ.hpp), moved from
// modem-terminal's shared/radio/icom_civ.cpp at ab01ecb.

#include "radio_control/icom/icom_civ.hpp"

#include <algorithm>
#include <chrono>

namespace radio_control
{
namespace
{
constexpr std::byte fe{0xFE};
constexpr std::byte fd{0xFD};
constexpr std::array query_tx{std::byte{0x1C}, std::byte{0x00}};
constexpr std::array query_data{std::byte{0x1A}, std::byte{0x06}};
constexpr std::array query_input{std::byte{0x1A}, std::byte{0x05}, std::byte{0x00}, std::byte{0x57}};
constexpr std::array tx_on{std::byte{0x1C}, std::byte{0x00}, std::byte{0x01}};
constexpr std::array tx_off{std::byte{0x1C}, std::byte{0x00}, std::byte{0x00}};
constexpr std::array data_on{std::byte{0x1A}, std::byte{0x06}, std::byte{0x01}, std::byte{0x01}};
// 1C 01: the antenna tuner. 00 out of line, 01 in line, and the sub-command's third value
// 02 "start tuning" IS DELIBERATELY ABSENT - it transmits (see set_tuner in the header).
constexpr std::array query_tuner{std::byte{0x1C}, std::byte{0x01}};
// 07: VFO select, which this radio does not offer a read-back for. 0F: split, which it does.
constexpr std::array select_vfo_a{std::byte{0x07}, std::byte{0x00}};
constexpr std::array select_vfo_b{std::byte{0x07}, std::byte{0x01}};
constexpr std::array query_split{std::byte{0x0F}};
constexpr std::array split_on{std::byte{0x0F}, std::byte{0x01}};
constexpr std::array split_off{std::byte{0x0F}, std::byte{0x00}};
constexpr std::array tuner_in_line{std::byte{0x1C}, std::byte{0x01}, std::byte{0x01}};
constexpr std::array tuner_out_of_line{std::byte{0x1C}, std::byte{0x01}, std::byte{0x00}};
constexpr std::array usb_input{std::byte{0x1A}, std::byte{0x05}, std::byte{0x00}, std::byte{0x57}, std::byte{0x03}};
constexpr std::uint32_t reply_timeout_ms = 300U;
constexpr std::uint32_t maximum_transmit_ms = 300000U;
constexpr std::uint32_t reply_poll_ms = 2U;
} // namespace

IcomCiv::~IcomCiv() noexcept
{
    static_cast<void>(unkey());
}

Status IcomCiv::configure(const IcomCivConfiguration& configuration) noexcept
{
    // Reconfiguration never replaces TX authority or an opened link: disabling
    // or changing the endpoint while keyed or mid-restore would let unkey()
    // short-circuit to success without ever sending OFF. Configure before the
    // first open; to rebind an opened link, checked-unkey this owner, retire
    // it and construct a fresh native composition.
    if (mMayBeTransmitting || mSettingsChanged || mSerial.is_open())
    {
        return {StatusCode::busy, "CI-V configure refused: Unkey and retire this owner before rebinding"};
    }

    if (configuration.enabled && (configuration.port.front() == '\0' || configuration.port.back() != '\0' || (configuration.baud != 9600U && configuration.baud != 19200U)))
    {
        return {StatusCode::invalid_configuration, "IC-9100 requires a serial port and 9600 or 19200 baud"};
    }

    const auto is_frame_byte = [](const std::uint8_t address) noexcept { return address == 0xFEU || address == 0xFDU; };

    if (configuration.enabled &&
        (is_frame_byte(configuration.radio_address) || is_frame_byte(configuration.controller_address) || configuration.radio_address == configuration.controller_address))
    {
        return {StatusCode::invalid_configuration, "CI-V addresses must differ and cannot be FE or FD"};
    }

    mConfiguration = configuration;
    mState.store(configuration.enabled ? RadioControlState::disconnected : RadioControlState::disabled);
    return Status::success();
}

Capabilities IcomCiv::capabilities() const noexcept
{
    return {.antenna_tuner = true, .split = true, .vfo_select = true, .vfo_readback = false};
}

RadioControlState IcomCiv::state() const noexcept
{
    return mState.load(std::memory_order_acquire);
}

bool IcomCiv::transmit_expired() const noexcept
{
    return mMayBeTransmitting && mClock.now_ms() - mKeyedAt >= maximum_transmit_ms;
}

Result<std::size_t> IcomCiv::exchange(std::span<const std::byte> command, std::span<std::byte> reply, bool acknowledgment) noexcept
{
    if (command.empty() || command.size() > 16U)
    {
        return Status{StatusCode::invalid_argument, "Invalid CI-V command length"};
    }

    // Discard only a bounded amount of stale input before this transaction.
    // CI-V ACKs carry no request ID: never pipeline commands or share this port.
    std::array<std::byte, 64U> bytes{};
    bool input_empty = false;

    for (unsigned attempt = 0U; attempt < 8U; ++attempt)
    {
        const auto read = mSerial.read_available(bytes);

        if (!read)
        {
            return read.error();
        }

        if (read.value() == 0U)
        {
            input_empty = true;
            break;
        }
    }

    if (!input_empty)
    {
        return Status{StatusCode::busy, "CI-V input is busy; command not sent"};
    }

    const auto radio_address = static_cast<std::byte>(mConfiguration.radio_address);
    const auto controller_address = static_cast<std::byte>(mConfiguration.controller_address);
    std::array<std::byte, 21U> output{};
    output[0] = fe;
    output[1] = fe;
    output[2] = radio_address;
    output[3] = controller_address;
    std::copy(command.begin(), command.end(), output.begin() + 4);
    output[4U + command.size()] = fd;
    const auto written = mSerial.write_all(std::span{output}.first(command.size() + 5U));

    if (!written.is_ok())
    {
        return written;
    }

    std::array<std::byte, 64U> frame{};
    std::size_t used = 0U;
    const auto started = mClock.now_ms();

    while (mClock.now_ms() - started < reply_timeout_ms)
    {
        const auto read = mSerial.read_available(bytes);

        if (!read)
        {
            return read.error();
        }

        for (const auto byte : std::span{bytes}.first(read.value()))
        {
            if (used < 2U)
            {
                used = byte == fe ? used + 1U : 0U;
                frame[0] = fe;
                frame[1] = fe;
                continue;
            }

            if (used == 2U && byte == fe)
            {
                continue;
            }

            if (used == frame.size())
            {
                return Status{StatusCode::io_error, "CI-V reply exceeds the bounded frame"};
            }

            frame[used++] = byte;

            if (byte != fd)
            {
                continue;
            }

            const auto length = used;
            used = 0U;

            if (length < 6U || frame[2] != controller_address || frame[3] != radio_address)
            {
                continue; // Ignore interface echo and unsolicited transceive frames.
            }

            const auto payload = std::span{frame}.subspan(4U, length - 5U);

            if (payload.size() == 1U && payload[0] == std::byte{0xFA})
            {
                return Status{StatusCode::io_error, "IC-9100 rejected the CI-V command"};
            }

            if (acknowledgment)
            {
                if (payload.size() == 1U && payload[0] == std::byte{0xFB})
                {
                    return std::size_t{0U};
                }
            }
            else if (payload.size() >= command.size() && std::equal(command.begin(), command.end(), payload.begin()))
            {
                const auto data = payload.subspan(command.size());

                if (data.size() > reply.size())
                {
                    return Status{StatusCode::buffer_too_small, "CI-V response payload is too large"};
                }

                std::copy(data.begin(), data.end(), reply.begin());
                return data.size();
            }
        }

        mClock.sleep_ms(reply_poll_ms);
    }

    return Status{StatusCode::timeout, "IC-9100 CI-V response timed out"};
}

Status IcomCiv::ensure_open() noexcept
{
    if (mSerial.is_open())
    {
        return Status::success();
    }

    // The link binds the CI-V serial shape itself (control lines never
    // asserted, short write timeout); the protocol only names the endpoint.
    return mSerial.open(mConfiguration.port.data(), mConfiguration.baud);
}

Status IcomCiv::write_command(std::span<const std::byte> command) noexcept
{
    const auto result = exchange(command, {}, true);
    return result ? Status::success() : result.error();
}

Status IcomCiv::set_frequency(std::uint64_t hertz) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    // Retuning a radio that may be transmitting would move that energy to another
    // frequency, so this refuses exactly where key() does and for the same reason.
    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "CI-V may be transmitting; Unkey before retuning"};
    }

    if (hertz < 1800000U || hertz > 54000000U)
    {
        return {StatusCode::invalid_argument, "IC-9100 CI-V retune limited to 1.8-54 MHz"};
    }

    // The port is opened HERE and not only in key(): a channel cycle retunes before it has
    // ever transmitted, and the first attempt failed on exactly this - "native serial read
    // requires an open port", from exchange() reading a port nothing had opened.
    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // CI-V 05 carries the frequency as five BCD bytes, LEAST significant pair first:
    // 10 Hz/1 Hz, then kHz, then 100 kHz, then MHz, then 100 MHz. 14.109 MHz is
    // 00 90 10 14 00.
    std::array<std::byte, 6U> command{std::byte{0x05}};
    std::uint64_t remaining = hertz;

    for (std::size_t index = 0U; index < 5U; ++index)
    {
        const auto low = static_cast<unsigned>(remaining % 10U);
        remaining /= 10U;
        const auto high = static_cast<unsigned>(remaining % 10U);
        remaining /= 10U;
        command[index + 1U] = static_cast<std::byte>((high << 4U) | low);
    }

    const Status written = write_command(command);

    if (!written.is_ok())
    {
        return written;
    }

    // READ BACK, because an acknowledgment can be lost and a silently untuned radio would
    // transmit on the previous channel - which is the one failure this whole path exists to
    // avoid.
    std::uint64_t readback = 0U;

    if (const Status read = read_frequency(readback); !read.is_ok())
    {
        return {StatusCode::io_error, "CI-V retune not confirmed; frequency unknown"};
    }

    if (readback != hertz)
    {
        return {StatusCode::io_error, "CI-V retune read back a different frequency"};
    }

    return Status::success();
}

Status IcomCiv::read_frequency(std::uint64_t& hertz) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // The reply to 03 is five BCD bytes, least significant pair first.
    constexpr std::array query_frequency{std::byte{0x03}};
    std::array<std::byte, 5U> reply{};
    const auto observed = exchange(query_frequency, reply, false);

    if (!observed || observed.value() != reply.size())
    {
        return {StatusCode::io_error, "CI-V frequency not readable"};
    }

    std::uint64_t value = 0U;
    std::uint64_t scale = 1U;

    for (const std::byte digit : reply)
    {
        const auto pair = std::to_integer<unsigned>(digit);
        value += ((pair & 0x0FU) + ((pair >> 4U) * 10U)) * scale;
        scale *= 100U;
    }

    hertz = value;
    return Status::success();
}

Status IcomCiv::select_vfo(bool vfo_b) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "CI-V may be transmitting; Unkey before changing VFO"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // NO READ-BACK EXISTS for 07, so this returns success on an acknowledgment alone - the
    // only call here that does. The caller confirms by effect; see the header.
    return vfo_b ? write_command(select_vfo_b) : write_command(select_vfo_a);
}

Status IcomCiv::swap_vfo() noexcept
{
    return {StatusCode::unavailable, "CI-V selects VFO A or B by name; no swap"};
}

Status IcomCiv::set_split(bool split) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "CI-V may be transmitting; Unkey before changing split"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    const Status written = split ? write_command(split_on) : write_command(split_off);

    if (!written.is_ok())
    {
        return written;
    }

    return confirm_split(split);
}

Status IcomCiv::confirm_split(bool split) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }
    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // Read back, because this decides which frequency the next transmission leaves on. The
    // reply is one byte: 00 simplex, 01 split. This radio can also report duplex offsets
    // here, which are neither, so anything else is reported rather than assumed harmless.
    std::array<std::byte, 1U> reply{};
    const auto observed = exchange(query_split, reply, false);

    if (!observed || observed.value() != reply.size())
    {
        return {StatusCode::io_error, "CI-V split not confirmed; transmit frequency unknown"};
    }

    const std::byte wanted = split ? std::byte{0x01} : std::byte{0x00};

    if (reply[0] != wanted)
    {
        return {StatusCode::io_error, "CI-V split read back a state we did not ask for"};
    }

    return Status::success();
}

Status IcomCiv::confirm_idle_receive() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }
    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "CI-V may be transmitting; Unkey first"};
    }
    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }
    std::array<std::byte, 1U> current{};
    const auto observed = exchange(query_tx, current, false);
    if (!observed || observed.value() != current.size() || current[0] != std::byte{0x00})
    {
        return {StatusCode::unavailable, "IC-9100 did not confirm idle RX"};
    }
    return Status::success();
}

Status IcomCiv::force_unkey() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // Unconditional, unlike unkey(): a radio left keyed by a killed run is not recorded in
    // any state this object holds, so the only way to release it is to ask the radio.
    const Status written = write_command(tx_off);
    std::array<std::byte, 1U> current{};
    const auto observed = exchange(query_tx, current, false);

    if (!observed || observed.value() != 1U || current[0] != std::byte{0x00})
    {
        mState.store(RadioControlState::unknown, std::memory_order_release);
        mMayBeTransmitting = true; // read-back did not confirm RX: assume the worst and refuse to key
        return written.is_ok() ? Status{StatusCode::io_error, "CI-V RX not confirmed at start-up; check the radio"} : written;
    }

    mMayBeTransmitting = false;
    mState.store(RadioControlState::receive, std::memory_order_release);
    return Status::success();
}

Status IcomCiv::set_upper_sideband() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "CI-V may be transmitting; Unkey before changing mode"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // 06 01 01: mode USB, filter 1 (the widest), which is what an 8FSK tone set spanning
    // 750-2500 Hz needs. The DATA sub-mode is NOT touched here: key() saves and sets that
    // around each transmission and restores it afterwards.
    constexpr std::array usb_mode{std::byte{0x06}, std::byte{0x01}, std::byte{0x01}};
    const Status written = write_command(usb_mode);

    if (!written.is_ok())
    {
        return written;
    }

    // Read back, for the same reason the frequency is: a lost acknowledgment would leave the
    // radio on whatever mode the band remembered, and on LSB every transmission is wrong.
    constexpr std::array query_mode{std::byte{0x04}};
    std::array<std::byte, 2U> reply{};
    const auto observed = exchange(query_mode, reply, false);

    if (!observed || observed.value() != reply.size())
    {
        return {StatusCode::io_error, "CI-V mode not confirmed; mode unknown"};
    }

    if (reply[0] != std::byte{0x01})
    {
        return {StatusCode::io_error, "CI-V mode read back something other than USB"};
    }

    return Status::success();
}

Status IcomCiv::set_tuner(bool in_line) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "CI-V may be transmitting; Unkey before switching the antenna tuner"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    const Status written = in_line ? write_command(tuner_in_line) : write_command(tuner_out_of_line);

    if (!written.is_ok())
    {
        return written;
    }

    // Read back, as the frequency and the mode are. The tuner state is remembered per band,
    // so a lost acknowledgment leaves it at whatever this band happened to remember - which
    // is exactly the switching this call exists to stop.
    std::array<std::byte, 1U> reply{};
    const auto observed = exchange(query_tuner, reply, false);

    if (!observed || observed.value() != reply.size())
    {
        return {StatusCode::io_error, "CI-V antenna tuner not confirmed; tuner state unknown"};
    }

    const std::byte wanted = in_line ? std::byte{0x01} : std::byte{0x00};

    if (reply[0] != wanted)
    {
        return {StatusCode::io_error, "CI-V antenna tuner read back the state we did not ask for"};
    }

    return Status::success();
}

Status IcomCiv::fail_key(Status failure) noexcept
{
    const auto recovered = unkey();

    if (!recovered.is_ok())
    {
        return recovered;
    }

    mState.store(RadioControlState::fault, std::memory_order_release);
    return failure;
}

Status IcomCiv::key(std::chrono::milliseconds settle) noexcept
{
    if (settle.count() < 0 || settle.count() >= maximum_transmit_ms)
    {
        return {StatusCode::invalid_argument, "Transmit settle must be nonnegative and shorter than the software TX limit"};
    }

    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting || mSettingsChanged)
    {
        return {StatusCode::busy, "CI-V recovery pending; Stop / Unkey before another TX"};
    }

    mState.store(RadioControlState::preparing, std::memory_order_release);

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return fail_key(opened);
    }

    std::array<std::byte, 1U> current{};
    const auto observed = exchange(query_tx, current, false);

    if (!observed || observed.value() != 1U || current[0] != std::byte{0x00})
    {
        // Do not unkey a transmission that this instance did not initiate.
        mState.store(RadioControlState::unknown, std::memory_order_release);
        return {StatusCode::unavailable, "IC-9100 did not confirm idle RX; TX not started"};
    }

    const auto mode = exchange(query_data, mSavedDataMode, false);

    if (!mode || mode.value() != 2U || std::to_integer<unsigned>(mSavedDataMode[0]) > 1U || std::to_integer<unsigned>(mSavedDataMode[1]) > 3U)
    {
        return fail_key({StatusCode::io_error, "Cannot snapshot IC-9100 data mode/filter"});
    }

    const auto input = exchange(query_input, current, false);

    if (!input || input.value() != 1U || std::to_integer<unsigned>(current[0]) > 3U)
    {
        return fail_key({StatusCode::io_error, "Cannot snapshot IC-9100 data modulation input"});
    }

    mSavedDataInput = current[0];
    mSettingsChanged = true; // Even a failed acknowledgment may have applied.
    auto status = write_command(usb_input);

    if (status.is_ok())
    {
        status = write_command(data_on);
    }

    if (status.is_ok())
    {
        mMayBeTransmitting = true; // Set before sending, not after ACK.
        mKeyedAt = mClock.now_ms();
        status = write_command(tx_on);
    }

    if (!status.is_ok())
    {
        return fail_key(status);
    }

    const auto keyed = exchange(query_tx, current, false);

    if (!keyed || keyed.value() != 1U || current[0] != std::byte{0x01})
    {
        return fail_key({StatusCode::io_error, "IC-9100 did not confirm TX; audio inhibited"});
    }

    // Control-thread settling interval. No modem preamble has been consumed yet.
    const auto settle_ms = static_cast<std::uint32_t>(settle.count());
    const auto keyed_elapsed = mClock.now_ms() - mKeyedAt;
    if (keyed_elapsed >= maximum_transmit_ms || settle_ms >= maximum_transmit_ms - keyed_elapsed)
    {
        return fail_key({StatusCode::timeout, "Transmit settle would reach the software TX limit"});
    }
    mClock.sleep_ms(settle_ms);
    if (transmit_expired())
    {
        return fail_key({StatusCode::timeout, "Software TX limit reached during transmit settle"});
    }
    mState.store(RadioControlState::transmitting, std::memory_order_release);
    return Status::success();
}

Status IcomCiv::unkey() noexcept
{
    if (!mConfiguration.enabled || (!mMayBeTransmitting && !mSettingsChanged))
    {
        return Status::success();
    }

    mState.store(RadioControlState::restoring, std::memory_order_release);

    if (mMayBeTransmitting)
    {
        const auto command = write_command(tx_off);
        std::array<std::byte, 1U> current{};
        const auto observed = exchange(query_tx, current, false);

        if (!observed || observed.value() != 1U || current[0] != std::byte{0x00})
        {
            mState.store(RadioControlState::unknown, std::memory_order_release);
            return command.is_ok() ? Status{StatusCode::io_error, "CI-V RX not confirmed; inhibit radio physically and retry Stop"} : command;
        }

        mMayBeTransmitting = false; // Readback confirms RX even if ACK was lost.
    }

    if (mSettingsChanged)
    {
        auto input = usb_input;
        input.back() = mSavedDataInput;
        auto mode = data_on;
        mode[2] = mSavedDataMode[0];
        mode[3] = mSavedDataMode[1];
        const auto restored_input = write_command(input);
        const auto restored_mode = write_command(mode);

        if (!restored_input.is_ok() || !restored_mode.is_ok())
        {
            mState.store(RadioControlState::fault, std::memory_order_release);
            return {StatusCode::io_error, "Radio unkeyed but CI-V settings restore failed; retry Stop"};
        }

        mSettingsChanged = false;
    }

    mState.store(RadioControlState::receive, std::memory_order_release);
    return Status::success();
}

} // namespace radio_control
