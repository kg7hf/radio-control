// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Yaesu FT-817 CAT protocol owner (include/radio_control/yaesu/yaesu_ft817.hpp).

#include "radio_control/yaesu/yaesu_ft817.hpp"

#include <algorithm>
#include <chrono>

namespace radio_control
{
namespace
{
// Opcodes of the radio's CAT block (the manual's chart, pp.71-73).
constexpr std::uint8_t opcode_set_frequency = 0x01U;
constexpr std::uint8_t opcode_split_on = 0x02U;
constexpr std::uint8_t opcode_read_frequency_and_mode = 0x03U;
constexpr std::uint8_t opcode_set_mode = 0x07U;
constexpr std::uint8_t opcode_ptt_on = 0x08U;
constexpr std::uint8_t opcode_toggle_vfo = 0x81U;
constexpr std::uint8_t opcode_split_off = 0x82U;
constexpr std::uint8_t opcode_ptt_off = 0x88U;
constexpr std::uint8_t opcode_read_transmit_status = 0xF7U;
constexpr std::uint8_t opcode_read_eeprom = 0xBBU; // read only: the matching write, 0xBC, is never sent

constexpr std::uint8_t mode_usb = 0x01U;
constexpr std::uint8_t mode_dig = 0x0AU;

// A set command's one-byte answer: 00 when it changed something, F0 when refused
// or when the radio was already in the requested state.
constexpr std::uint8_t acknowledgment_already = 0xF0U;
constexpr std::uint8_t acknowledgment_changed = 0x00U;

// Transmit status byte: bit 7 is 1 while receiving. Bit 5 is 1 while split is on,
// relied on only while transmitting. The bench FT-817 read bit 5 as 0 keyed into a
// dummy load with no SPL on its display (2026-12-13), and Hamlib's ft817.c decodes
// the bit the same way.
constexpr std::uint8_t transmit_status_receiving = 0x80U;
constexpr std::uint8_t transmit_status_split_on = 0x20U;

// EEPROM bytes of the menu settings (ka7oei.com/ft817_memmap.html).
constexpr std::uint16_t eeprom_cat_rate_and_dig_mode = 0x64U; // 0x64: Menu 14 in bits 7-6; 0x65: Menu 26 in bits 7-5, Menu 08 in bits 2-0
constexpr std::uint16_t eeprom_tx_timeout = 0x66U;            // bits 4-0, Menu 49
constexpr std::uint16_t eeprom_dig_mic = 0x6AU;               // bits 6-0, Menu 25
constexpr std::uint16_t eeprom_dig_shift = 0x6DU;             // 0x6D and 0x6E, Menu 27
constexpr std::uint16_t eeprom_dig_disp = 0x6FU;              // 0x6F and 0x70, Menu 24
constexpr std::uint16_t eeprom_tx_power_and_antenna = 0x79U;  // 0x79: bits 1-0 TX power; 0x7A: Menu 07, one bit per band, 1 = REAR
constexpr std::uint16_t eeprom_antenna = 0x7AU;

constexpr std::uint64_t minimum_hertz = 1800000U;
constexpr std::uint64_t hf_top_hertz = 30000000U;
constexpr std::uint64_t maximum_hertz = 54000000U;

constexpr std::uint32_t reply_timeout_ms = 300U;
// The radio acknowledges a frequency change or a VFO toggle only once it has retuned:
// about 190 ms on the bench. A command sent before then gets no answer.
constexpr std::uint32_t retune_acknowledgment_timeout_ms = 600U;
constexpr std::uint32_t maximum_transmit_ms = 300000U;
constexpr std::uint32_t poll_ms = 2U;

[[nodiscard]] std::array<std::byte, 5U> block(std::uint8_t opcode, const std::array<std::uint8_t, 4U>& parameters) noexcept
{
    return {static_cast<std::byte>(parameters[0]), static_cast<std::byte>(parameters[1]), static_cast<std::byte>(parameters[2]), static_cast<std::byte>(parameters[3]),
            static_cast<std::byte>(opcode)};
}

// 10 Hz units as eight BCD digits, most significant pair first: 14.23456 MHz is 01 42 34 56.
[[nodiscard]] std::array<std::uint8_t, 4U> encode_frequency(std::uint64_t hertz) noexcept
{
    std::array<std::uint8_t, 4U> bcd{};
    std::uint64_t remaining = hertz / 10U;

    for (std::size_t index = bcd.size(); index > 0U; --index)
    {
        const auto pair = static_cast<unsigned>(remaining % 100U);
        remaining /= 100U;
        bcd[index - 1U] = static_cast<std::uint8_t>(((pair / 10U) << 4U) | (pair % 10U));
    }

    return bcd;
}

[[nodiscard]] bool decode_frequency(std::span<const std::byte> bcd, std::uint64_t& hertz) noexcept
{
    std::uint64_t value = 0U;

    for (const std::byte byte : bcd)
    {
        const auto pair = std::to_integer<unsigned>(byte);
        const auto high = pair >> 4U;
        const auto low = pair & 0x0FU;

        if (high > 9U || low > 9U)
        {
            return false;
        }

        value = value * 100U + high * 10U + low;
    }

    hertz = value * 10U;
    return true;
}

[[nodiscard]] std::uint8_t at(const std::array<std::byte, 2U>& data, std::size_t index) noexcept
{
    return std::to_integer<std::uint8_t>(data[index]);
}
} // namespace

YaesuFt817::~YaesuFt817() noexcept
{
    static_cast<void>(unkey());
}

Status YaesuFt817::configure(const Ft817Configuration& configuration) noexcept
{
    // As for the Icom owner: reconfiguration never replaces TX authority or an
    // opened link. Configure before the first open.
    if (mMayBeTransmitting || mSerial.is_open())
    {
        return {StatusCode::busy, "FT-817 configure refused: Unkey and retire this owner before rebinding"};
    }

    if (configuration.enabled && (configuration.port.front() == '\0' || configuration.port.back() != '\0' || (configuration.baud != 4800U && configuration.baud != 9600U && configuration.baud != 38400U)))
    {
        return {StatusCode::invalid_configuration, "FT-817 requires a serial port and 4800, 9600 or 38400 baud"};
    }

    mConfiguration = configuration;
    mState.store(configuration.enabled ? RadioControlState::disconnected : RadioControlState::disabled);
    return Status::success();
}

Capabilities YaesuFt817::capabilities() const noexcept
{
    return {.antenna_tuner = false, .split = true, .vfo_select = false, .vfo_readback = false, .vfo_swap = true};
}

RadioControlState YaesuFt817::state() const noexcept
{
    return mState.load(std::memory_order_acquire);
}

bool YaesuFt817::transmit_expired() const noexcept
{
    return mMayBeTransmitting && mClock.now_ms() - mKeyedAt >= maximum_transmit_ms;
}

std::uint8_t YaesuFt817::data_mode() const noexcept
{
    return mConfiguration.audio_path == Ft817AudioPath::data_jack_dig ? mode_dig : mode_usb;
}

std::uint8_t YaesuFt817::antenna_band_bit(std::uint64_t hertz) noexcept
{
    if (hertz >= minimum_hertz && hertz <= hf_top_hertz)
    {
        return 0x01U; // HF
    }

    if (hertz > hf_top_hertz && hertz <= maximum_hertz)
    {
        return 0x02U; // 6 m
    }

    return 0U;
}

Status YaesuFt817::ensure_open() noexcept
{
    if (mSerial.is_open())
    {
        return Status::success();
    }

    // The link binds the serial shape itself (control lines never asserted: on
    // an interface that keys PTT from RTS a raised line transmits).
    return mSerial.open(mConfiguration.port.data(), mConfiguration.baud);
}

Status YaesuFt817::query(std::uint8_t opcode, std::array<std::uint8_t, 4U> parameters, std::span<std::byte> reply) noexcept
{
    // Discard a bounded amount of stale input. The radio has no request ID and
    // no framing, so a late byte would be taken for this reply.
    std::array<std::byte, 16U> scratch{};
    bool input_empty = false;

    for (unsigned attempt = 0U; attempt < 8U; ++attempt)
    {
        const auto read = mSerial.read_available(scratch);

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
        return {StatusCode::busy, "FT-817 CAT input is busy; command not sent"};
    }

    const auto command_block = block(opcode, parameters);

    if (const Status written = mSerial.write_all(command_block); !written.is_ok())
    {
        return written;
    }

    std::size_t used = 0U;
    const auto started = mClock.now_ms();

    while (used < reply.size() && mClock.now_ms() - started < reply_timeout_ms)
    {
        const auto read = mSerial.read_available(reply.subspan(used));

        if (!read)
        {
            return read.error();
        }

        used += read.value();

        if (used < reply.size())
        {
            mClock.sleep_ms(poll_ms);
        }
    }

    if (used < reply.size())
    {
        return {StatusCode::timeout, "FT-817 CAT response timed out"};
    }

    return Status::success();
}

Status YaesuFt817::command(std::uint8_t opcode, std::array<std::uint8_t, 4U> parameters, std::uint32_t acknowledgment_wait_ms) noexcept
{
    std::array<std::byte, 1U> acknowledgment{};
    std::array<std::byte, 16U> scratch{};

    for (unsigned attempt = 0U; attempt < 8U; ++attempt)
    {
        const auto read = mSerial.read_available(scratch);

        if (!read)
        {
            return read.error();
        }

        if (read.value() == 0U)
        {
            break;
        }

        if (attempt == 7U)
        {
            return {StatusCode::busy, "FT-817 CAT input is busy; command not sent"};
        }
    }

    if (const Status written = mSerial.write_all(block(opcode, parameters)); !written.is_ok())
    {
        return written;
    }

    // The radio answers a set command with one byte (00, or F0 for a refusal or
    // a state it is already in). Take it if it comes so it is not read as the
    // next reply; its value is not used, because the caller reads back.
    const auto started = mClock.now_ms();

    while (mClock.now_ms() - started < acknowledgment_wait_ms)
    {
        const auto read = mSerial.read_available(acknowledgment);

        if (!read)
        {
            return read.error();
        }

        if (read.value() != 0U)
        {
            break;
        }

        mClock.sleep_ms(poll_ms);
    }

    return Status::success();
}

Status YaesuFt817::read_frequency_and_mode(std::uint64_t& hertz, std::uint8_t& mode) noexcept
{
    std::array<std::byte, 5U> reply{};

    if (const Status observed = query(opcode_read_frequency_and_mode, {}, reply); !observed.is_ok())
    {
        return {StatusCode::io_error, "FT-817 frequency not readable"};
    }

    if (!decode_frequency(std::span{reply}.first(4U), hertz))
    {
        return {StatusCode::io_error, "FT-817 frequency reply is not BCD"};
    }

    mode = std::to_integer<std::uint8_t>(reply[4]);
    return Status::success();
}

Status YaesuFt817::read_transmit_status(std::uint8_t& status) noexcept
{
    std::array<std::byte, 1U> reply{};

    if (const Status observed = query(opcode_read_transmit_status, {}, reply); !observed.is_ok())
    {
        return observed;
    }

    status = std::to_integer<std::uint8_t>(reply[0]);
    return Status::success();
}

Status YaesuFt817::read_eeprom(std::uint16_t address, std::array<std::byte, 2U>& data) noexcept
{
    const std::array<std::uint8_t, 4U> parameters{static_cast<std::uint8_t>(address >> 8U), static_cast<std::uint8_t>(address & 0xFFU), 0U, 0U};
    return query(opcode_read_eeprom, parameters, data);
}

Status YaesuFt817::read_frequency(std::uint64_t& hertz) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    std::uint8_t mode{};
    return read_frequency_and_mode(hertz, mode);
}

Status YaesuFt817::set_frequency(std::uint64_t hertz) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    // Retuning a keyed radio would move that energy to another frequency.
    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; Unkey before retuning"};
    }

    if (hertz < minimum_hertz || hertz > maximum_hertz || hertz % 10U != 0U)
    {
        return {StatusCode::invalid_argument, "FT-817 retune is limited to 1.8-54 MHz in 10 Hz steps"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    if (const Status written = command(opcode_set_frequency, encode_frequency(hertz), retune_acknowledgment_timeout_ms); !written.is_ok())
    {
        return written;
    }

    // Read back: an acknowledgment can be lost, and a radio left on the
    // previous channel would transmit there.
    std::uint64_t readback = 0U;
    std::uint8_t mode{};

    if (const Status read = read_frequency_and_mode(readback, mode); !read.is_ok())
    {
        return {StatusCode::io_error, "FT-817 retune not confirmed; frequency unknown"};
    }

    if (readback != hertz)
    {
        return {StatusCode::io_error, "FT-817 retune read back a different frequency"};
    }

    return Status::success();
}

Status YaesuFt817::set_upper_sideband() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; Unkey before changing mode"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // A wrong DIG menu would show later as a frequency that does not read back; say so now, with the mode untouched.
    if (const Status menus = check_data_menus(); !menus.is_ok())
    {
        return menus;
    }

    if (const Status written = command(opcode_set_mode, {data_mode(), 0U, 0U, 0U}); !written.is_ok())
    {
        return written;
    }

    // A band change recalls the band's remembered mode, and a lost acknowledgment
    // would leave the radio there, so the mode is read back.
    std::uint64_t hertz{};
    std::uint8_t mode{};

    if (const Status read = read_frequency_and_mode(hertz, mode); !read.is_ok())
    {
        return {StatusCode::io_error, "FT-817 mode not confirmed; mode unknown"};
    }

    if (mode != data_mode())
    {
        return {StatusCode::io_error, "FT-817 mode read back something other than the data mode"};
    }

    return Status::success();
}

Status YaesuFt817::check_data_menus() noexcept
{
    if (mConfiguration.audio_path != Ft817AudioPath::data_jack_dig)
    {
        return Status::success();
    }

    Ft817Settings settings{};

    if (const Status read = read_settings(settings); !read.is_ok())
    {
        return read;
    }

    if (settings.dig_mode != 4U)
    {
        return {StatusCode::unavailable, "FT-817 Menu 26 DIG MODE must be USER-U for the DATA jack"};
    }

    if (settings.dig_shift_raw != 0U || settings.dig_disp_raw != 0U)
    {
        return {StatusCode::unavailable, "FT-817 Menus 24 DIG DISP and 27 DIG SHIFT must be 0 for the DATA jack"};
    }

    return Status::success();
}

Status YaesuFt817::set_tuner(bool in_line) noexcept
{
    if (in_line)
    {
        return {StatusCode::unavailable, "The FT-817 has no antenna tuner"};
    }

    return Status::success();
}

Status YaesuFt817::select_vfo(bool /*vfo_b*/) noexcept
{
    return {StatusCode::unavailable, "The FT-817 selects its VFO by a toggle with no read-back; use swap_vfo"};
}

Status YaesuFt817::swap_vfo() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; Unkey before changing VFO"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // Opcode 81 toggles A/B and reports nothing about which one is selected; the
    // caller confirms the swap by the frequency it reads afterwards. The toggle
    // retunes the radio, which acknowledges only once it has retuned and ignores
    // a command sent before then, so the read-back waits for that acknowledgment
    // as a frequency change does (the bench FT-817 failed every parked scan's
    // first read after a 100 ms wait, 2026-12-13).
    return command(opcode_toggle_vfo, {}, retune_acknowledgment_timeout_ms);
}

Status YaesuFt817::set_split(bool split) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; Unkey before changing split"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // There is no receive-time read of split (the transmit status byte reads FF while
    // receiving), and the answer F0 means either "already in that state" or "refused",
    // so F0 alone cannot confirm a state. This handshake assumes 00 truthfully
    // reports an applied change, as observed for set commands on 2026-11-29; the
    // split-specific sequence still needs bench qualification. The radio is sent
    // the opposite block, whatever it answers, and then the requested one, which must
    // answer 00, and then the requested one again, which must answer F0. A refusal,
    // a lost answer, or repeated 00 fails here. A false 00 then F0 without an actual
    // change cannot be detected by this receive-time handshake. The opposite state
    // lasts one block, in
    // receive only (refused above while TX may be in progress).
    std::array<std::byte, 1U> answer{};

    if (const Status opposite = query(split ? opcode_split_off : opcode_split_on, {}, answer); !opposite.is_ok())
    {
        return {StatusCode::io_error, "FT-817 split not confirmed; transmit frequency unknown"};
    }

    if (const Status requested = query(split ? opcode_split_on : opcode_split_off, {}, answer); !requested.is_ok())
    {
        return {StatusCode::io_error, "FT-817 split not confirmed; transmit frequency unknown"};
    }

    if (std::to_integer<std::uint8_t>(answer[0]) != acknowledgment_changed)
    {
        return {StatusCode::io_error, split ? "FT-817 did not confirm split on (no change accepted)"
                                            : "FT-817 did not confirm split off (no change accepted); not simplex"};
    }

    // Under that acknowledgement contract, repeating the request answers F0.
    // Repeated 00 is rejected; this is not an independent read-back of split.
    if (const Status again = query(split ? opcode_split_on : opcode_split_off, {}, answer); !again.is_ok())
    {
        return {StatusCode::io_error, "FT-817 split not confirmed; transmit frequency unknown"};
    }

    if (std::to_integer<std::uint8_t>(answer[0]) != acknowledgment_already)
    {
        return {StatusCode::io_error, split ? "FT-817 accepted split on but did not stay there"
                                            : "FT-817 accepted split off but did not stay there; not simplex"};
    }

    return Status::success();
}

Status YaesuFt817::confirm_split(bool split) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; split is confirmed in receive"};
    }

    // A consistency check only, never a TX gate: set_split() is the positive
    // confirmation. The radio is sent the block for the state expected; 00 means it
    // was not in that state (and now is), so the check fails. F0 is consistent with
    // the expected state but also with a refusal, so a pass here proves nothing about
    // simplex. The block is idempotent, so it never moves the radio away from `split`,
    // and it does not toggle split on every scan step.
    std::array<std::byte, 1U> answer{};

    if (const Status asked = query(split ? opcode_split_on : opcode_split_off, {}, answer); !asked.is_ok())
    {
        return {StatusCode::io_error, "FT-817 split not confirmed; transmit frequency unknown"};
    }

    if (std::to_integer<std::uint8_t>(answer[0]) != acknowledgment_already)
    {
        return {StatusCode::io_error, split ? "FT-817 split on not confirmed: the radio was not already split"
                                            : "FT-817 split off not confirmed: the radio was still split"};
    }

    return Status::success();
}

Status YaesuFt817::confirm_idle_receive() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; Unkey first"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    std::uint8_t status{};

    if (const Status read = read_transmit_status(status); !read.is_ok() || (status & transmit_status_receiving) == 0U)
    {
        return {StatusCode::unavailable, "FT-817 did not confirm idle RX"};
    }

    return Status::success();
}

Status YaesuFt817::force_unkey() noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // Unconditional: a radio left keyed by a killed run is recorded nowhere in
    // this object, so the only way to release it is to ask the radio. (The radio
    // answers F0 when it is already receiving, which is not a failure.)
    const Status written = command(opcode_ptt_off);
    std::uint8_t status{};

    if (const Status read = read_transmit_status(status); !read.is_ok() || (status & transmit_status_receiving) == 0U)
    {
        mState.store(RadioControlState::unknown, std::memory_order_release);
        mMayBeTransmitting = true; // read-back did not confirm RX: assume the worst: key() is then not started
        return written.is_ok() ? Status{StatusCode::io_error, "FT-817 RX not confirmed at start-up; check the radio"} : written;
    }

    mMayBeTransmitting = false;
    mState.store(RadioControlState::receive, std::memory_order_release);
    return Status::success();
}

Status YaesuFt817::fail_key(Status failure) noexcept
{
    const auto recovered = unkey();

    if (!recovered.is_ok())
    {
        return recovered;
    }

    mState.store(RadioControlState::fault, std::memory_order_release);
    return failure;
}

Status YaesuFt817::key(std::chrono::milliseconds settle) noexcept
{
    if (settle.count() < 0 || settle.count() >= maximum_transmit_ms)
    {
        return {StatusCode::invalid_argument, "Transmit settle must be nonnegative and shorter than the software TX limit"};
    }

    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 recovery pending; Stop / Unkey before another TX"};
    }

    mState.store(RadioControlState::preparing, std::memory_order_release);

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return fail_key(opened);
    }

    std::uint8_t status{};

    if (const Status read = read_transmit_status(status); !read.is_ok() || (status & transmit_status_receiving) == 0U)
    {
        // Do not unkey a transmission this owner did not start.
        mState.store(RadioControlState::unknown, std::memory_order_release);
        return {StatusCode::unavailable, "FT-817 did not confirm idle RX; TX not started"};
    }

    std::uint64_t hertz{};
    std::uint8_t mode{};

    if (const Status read = read_frequency_and_mode(hertz, mode); !read.is_ok())
    {
        return fail_key(read);
    }

    // Transmitting modem audio in any other mode puts it on the wrong sideband or
    // through the wrong input.
    if (mode != data_mode())
    {
        return fail_key({StatusCode::unavailable, "FT-817 is not in the data mode the audio path needs; TX not started"});
    }

    if (const Status menus = check_data_menus(); !menus.is_ok())
    {
        return fail_key(menus);
    }

    if (mConfiguration.require_front_antenna)
    {
        const auto band = antenna_band_bit(hertz);
        std::array<std::byte, 2U> eeprom{};

        if (band == 0U)
        {
            return fail_key({StatusCode::invalid_argument, "FT-817 frequency is outside the bands this driver keys on"});
        }

        if (const Status read = read_eeprom(eeprom_antenna, eeprom); !read.is_ok())
        {
            return fail_key({StatusCode::io_error, "FT-817 antenna selection not readable; TX not started"});
        }

        if ((at(eeprom, 0U) & band) != 0U)
        {
            return fail_key({StatusCode::unavailable, "FT-817 Menu 07 ANTENNA selects REAR for this band; set FRONT"});
        }
    }

    mMayBeTransmitting = true; // Set before sending, not after the acknowledgment.
    mKeyedAt = mClock.now_ms();

    if (const Status keyed = command(opcode_ptt_on); !keyed.is_ok())
    {
        return fail_key(keyed);
    }

    if (const Status read = read_transmit_status(status); !read.is_ok() || (status & transmit_status_receiving) != 0U)
    {
        return fail_key({StatusCode::io_error, "FT-817 did not confirm TX; audio inhibited"});
    }

    // While transmitting, the status byte's split bit is documented as valid, so it is the one
    // read-back of split this radio gives in TX: a split left on would send this transmission
    // from the other VFO's frequency. Unkeyed before any audio.
    if ((status & transmit_status_split_on) != 0U)
    {
        return fail_key({StatusCode::io_error, "FT-817 reports split on while transmitting; unkeyed before audio"});
    }

    // Control-thread settling interval. No modem audio has been consumed yet.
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

Status YaesuFt817::unkey() noexcept
{
    if (!mConfiguration.enabled || !mMayBeTransmitting)
    {
        return Status::success();
    }

    mState.store(RadioControlState::restoring, std::memory_order_release);

    const Status written = command(opcode_ptt_off);
    std::uint8_t status{};

    if (const Status read = read_transmit_status(status); !read.is_ok() || (status & transmit_status_receiving) == 0U)
    {
        mState.store(RadioControlState::unknown, std::memory_order_release);
        return written.is_ok() ? Status{StatusCode::io_error, "FT-817 RX not confirmed; inhibit radio physically and retry Stop"} : written;
    }

    mMayBeTransmitting = false; // The read-back confirms RX even if the acknowledgment was lost.
    mState.store(RadioControlState::receive, std::memory_order_release);
    return Status::success();
}

Status YaesuFt817::read_settings(Ft817Settings& settings) noexcept
{
    if (!mConfiguration.enabled)
    {
        return Status::success();
    }

    if (mMayBeTransmitting)
    {
        return {StatusCode::busy, "FT-817 may be transmitting; Unkey before reading the settings"};
    }

    if (const Status opened = ensure_open(); !opened.is_ok())
    {
        return opened;
    }

    // Each read returns the byte at the address and the one after it.
    std::array<std::byte, 2U> rate_and_dig{};
    std::array<std::byte, 2U> timeout{};
    std::array<std::byte, 2U> mic{};
    std::array<std::byte, 2U> shift{};
    std::array<std::byte, 2U> disp{};
    std::array<std::byte, 2U> power_and_antenna{};

    const auto fetch = [this](std::uint16_t address, std::array<std::byte, 2U>& data) noexcept { return read_eeprom(address, data).is_ok(); };

    if (!fetch(eeprom_cat_rate_and_dig_mode, rate_and_dig) || !fetch(eeprom_tx_timeout, timeout) || !fetch(eeprom_dig_mic, mic) || !fetch(eeprom_dig_shift, shift) ||
        !fetch(eeprom_dig_disp, disp) || !fetch(eeprom_tx_power_and_antenna, power_and_antenna))
    {
        return {StatusCode::io_error, "FT-817 menu settings not readable"};
    }

    Ft817Settings decoded{};
    const auto rate_code = static_cast<unsigned>(at(rate_and_dig, 0U) >> 6U);
    decoded.cat_baud = rate_code == 0U ? 4800U : rate_code == 1U ? 9600U : rate_code == 2U ? 38400U : 0U;
    decoded.dig_mode = static_cast<std::uint8_t>(at(rate_and_dig, 1U) >> 5U);
    decoded.apo_hours = static_cast<std::uint8_t>(at(rate_and_dig, 1U) & 0x07U);
    decoded.tx_timeout_minutes = static_cast<std::uint8_t>(at(timeout, 0U) & 0x1FU);
    decoded.dig_mic = static_cast<std::uint8_t>(at(mic, 0U) & 0x7FU);
    decoded.dig_shift_raw = static_cast<std::uint16_t>((static_cast<unsigned>(at(shift, 0U)) << 8U) | at(shift, 1U));
    decoded.dig_disp_raw = static_cast<std::uint16_t>((static_cast<unsigned>(at(disp, 0U)) << 8U) | at(disp, 1U));
    decoded.tx_power = static_cast<std::uint8_t>(at(power_and_antenna, 0U) & 0x03U);
    decoded.antenna_rear_bands = static_cast<std::uint8_t>(at(power_and_antenna, 1U) & 0x3FU);
    settings = decoded;
    return Status::success();
}

} // namespace radio_control
