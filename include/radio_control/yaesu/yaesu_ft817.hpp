// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// Yaesu FT-817 CAT: the Radio for the FT-817 and FT-817ND.
//
// CAT is five-byte blocks, four parameters then the opcode, with no address,
// no echo and no frame delimiter. A reply has a fixed length for its opcode, so
// each transaction drains stale input, sends one block and reads exactly the
// reply it expects. The serial shape is 8 data bits, no parity and 2 stop bits
// on paper; the link opens the port with its own radio-safe options and the
// radio answers at 1 stop bit as well (bench-checked 2026-11-29 at 4800 baud).
//
// What the radio acknowledges is not trusted. A set command returns one byte
// (00 accepted, F0 refused, and F0 also when the radio is already in the
// requested state), so every change is confirmed by reading it back.
//
// There is deliberately no EEPROM write here. The radio keeps its menu settings
// in EEPROM, and a wrong write wipes calibration and memories, so the menus are
// set by hand and this class only reads them (read_settings, and the antenna
// check in key()).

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

// How the modem audio reaches the radio, which sets the operating mode a
// channel change selects and key() requires.
enum class Ft817AudioPath : std::uint8_t
{
    data_jack_dig, // the DATA jack: DIG mode, with Menu 26 DIG MODE set to USER-U for upper sideband
    mic_usb        // the microphone jack: USB mode
};

struct Ft817Configuration
{
    bool enabled{false};
    std::array<char, 32U> port{{'C', 'O', 'M', '4'}};
    std::uint32_t baud{4800U}; // Menu 14 CAT RATE: 4800, 9600 or 38400
    Ft817AudioPath audio_path{Ft817AudioPath::data_jack_dig};
    // Refuse to key while Menu 07 ANTENNA for the band in use selects REAR.
    bool require_front_antenna{true};
};

// The menu settings the radio keeps in EEPROM, as read. Layout from the
// community EEPROM map (ka7oei.com/ft817_memmap.html); the radio's firmware
// may differ, so a value is a report, not a guarantee.
struct Ft817Settings
{
    std::uint8_t antenna_rear_bands{}; // Menu 07, one bit per band, SET = REAR: bit0 HF, bit1 6 m, bit2 FM broadcast, bit3 air, bit4 2 m, bit5 70 cm
    std::uint32_t cat_baud{};          // Menu 14, 0 when the stored code is not a known rate
    std::uint8_t dig_mode{};           // Menu 26: 0 RTTY, 1 PSK31-L, 2 PSK31-U, 3 USER-L, 4 USER-U
    std::uint8_t apo_hours{};          // Menu 08, 0 = off
    std::uint8_t tx_timeout_minutes{}; // Menu 49 TOT TIME, 0 = off
    std::uint8_t dig_mic{};            // Menu 25, 0 to 100
    std::uint16_t dig_shift_raw{};     // Menu 27 as stored (sign in bit 15, magnitude in 10 Hz steps); 0 = no shift
    std::uint16_t dig_disp_raw{};      // Menu 24, same format
    std::uint8_t tx_power{};           // 0 high, 1 L3, 2 L2, 3 L1
};

// One control-thread owner; never call from the audio callback. Each
// transaction has a bounded response deadline. The injected serial link and
// clock outlive this object: the destructor still issues a best-effort unkey
// through them, and the explicit checked unkey remains the release boundary.
class YaesuFt817 final : public Radio
{
public:
    YaesuFt817(SerialLink& serial, Clock& clock) noexcept : mSerial{serial}, mClock{clock} {}
    ~YaesuFt817() noexcept;
    YaesuFt817(const YaesuFt817&) = delete;
    YaesuFt817& operator=(const YaesuFt817&) = delete;

    [[nodiscard]] Status configure(const Ft817Configuration& configuration) noexcept;

    // Split and VFO swap. No antenna tuner, and no VFO select: A/B is a toggle
    // (opcode 81) with no read-back, so ChannelControl parks by logical roles
    // (the scanning VFO and the other one), confirmed by frequency.
    [[nodiscard]] Capabilities capabilities() const noexcept override;

    [[nodiscard]] Status force_unkey() noexcept override;
    // Keys only on the channel the radio is on, in the data mode the audio path
    // needs, with the antenna for that band on FRONT (when required), and
    // confirms TX by reading the transmit status back.
    [[nodiscard]] Status key(std::chrono::milliseconds settle = normal_transmit_settle) noexcept override;
    [[nodiscard]] Status unkey() noexcept override;
    [[nodiscard]] bool transmit_expired() const noexcept override;
    [[nodiscard]] RadioControlState state() const noexcept override;

    // Opcode 01, 10 Hz resolution, 1.8 to 54 MHz; read back exactly.
    [[nodiscard]] Status set_frequency(std::uint64_t hertz) noexcept override;
    [[nodiscard]] Status read_frequency(std::uint64_t& hertz) noexcept override;
    // Upper sideband for the audio path: DIG mode (0A) for the DATA jack, USB (01)
    // for the microphone jack. Read back.
    [[nodiscard]] Status set_upper_sideband() noexcept override;
    // The FT-817 has no tuner: out of line is a no-op, in line is unavailable.
    [[nodiscard]] Status set_tuner(bool in_line) noexcept override;
    // Unavailable: the radio's VFO select is a toggle with no read-back.
    [[nodiscard]] Status select_vfo(bool vfo_b) noexcept override;
    // Opcode 81: the other VFO, A or B unknown. Its one-byte answer is taken and
    // not trusted; the caller confirms the swap by the frequency it reads.
    [[nodiscard]] Status swap_vfo() noexcept override;
    // In receive only, and the positive confirmation: the opposite block (82 before
    // 02, 02 before 82), then the requested one, which must answer 00, "accepted and
    // changed", then the requested one again, which must answer F0 (it stayed). F0
    // alone means already-in-that-state or refused, so it never confirms; a refusal,
    // a change answered but not made, or a lost answer fails. The radio has no receive-time read of split
    // (the transmit status byte reads FF while receiving). In TX, key() also checks
    // the transmit status byte's split bit.
    [[nodiscard]] Status set_split(bool split) noexcept override;
    // A weak consistency check, in receive only: the block for the state expected,
    // failing on 00 (it was not in that state). F0 passes, but F0 is also a refusal,
    // so this is never a TX gate; set_split() is. It never moves the radio away from
    // the expected state and does not toggle split.
    [[nodiscard]] Status confirm_split(bool split) noexcept override;
    [[nodiscard]] Status confirm_idle_receive() noexcept override;

    // Reads the menu settings from the radio's EEPROM. Read only, and refused
    // while a transmission may be in progress.
    [[nodiscard]] Status read_settings(Ft817Settings& settings) noexcept;
    // The antenna-bit mask of the band a frequency is in (bit0 HF up to bit5
    // 70 cm, as Ft817Settings::antenna_rear_bands), 0 for a frequency this
    // class does not key on.
    [[nodiscard]] static std::uint8_t antenna_band_bit(std::uint64_t hertz) noexcept;

private:
    [[nodiscard]] Status ensure_open() noexcept;
    // Sends one five-byte block and reads exactly reply.size() bytes.
    [[nodiscard]] Status query(std::uint8_t opcode, std::array<std::uint8_t, 4U> parameters, std::span<std::byte> reply) noexcept;
    // Sends one block and takes the one-byte acknowledgment if it comes within
    // the wait (a retune is acknowledged only after the radio has retuned, so
    // the next command must not be sent before). Its value is not trusted; the
    // caller reads the change back.
    [[nodiscard]] Status command(std::uint8_t opcode, std::array<std::uint8_t, 4U> parameters = {}, std::uint32_t acknowledgment_wait_ms = 100U) noexcept;
    [[nodiscard]] Status read_frequency_and_mode(std::uint64_t& hertz, std::uint8_t& mode) noexcept;
    [[nodiscard]] Status read_transmit_status(std::uint8_t& status) noexcept;
    [[nodiscard]] Status read_eeprom(std::uint16_t address, std::array<std::byte, 2U>& data) noexcept;
    // The DATA jack needs Menu 26 DIG MODE on USER-U and Menus 24 DIG DISP and 27 DIG SHIFT at zero:
    // in the radio's RTTY and PSK31 digital modes it shifts the frequency it reports (2.12 kHz on
    // the bench), and a nonzero shift moves the audio off the dial. Read only; not a check on the
    // microphone-jack path.
    [[nodiscard]] Status check_data_menus() noexcept;
    [[nodiscard]] Status fail_key(Status failure) noexcept;
    [[nodiscard]] std::uint8_t data_mode() const noexcept;

    SerialLink& mSerial;
    Clock& mClock;
    Ft817Configuration mConfiguration{};
    std::atomic<RadioControlState> mState{RadioControlState::disabled};
    bool mMayBeTransmitting{};
    std::uint32_t mKeyedAt{};
};

} // namespace radio_control
