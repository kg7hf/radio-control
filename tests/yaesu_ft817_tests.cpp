// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// The Yaesu FT-817 CAT protocol against a simulated radio and a fake clock. No
// device opens and no test waits in real time. The simulator answers as the bench
// radio did on 2026-11-29 (acknowledgments 00 and F0, F7 reading FF in receive).
#include "radio_control/channel_control.hpp"
#include "radio_control/yaesu/yaesu_ft817.hpp"

#include "simulated_ft817_radio.hpp"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <cstring>

namespace
{

using radio_control::ChannelControl;
using radio_control::ChannelControlConfiguration;
using radio_control::Clock;
using radio_control::Ft817AudioPath;
using radio_control::Ft817Configuration;
using radio_control::Ft817Settings;
using radio_control::RadioControlState;
using radio_control::StatusCode;
using radio_control::YaesuFt817;
using radio_control_tests::SimulatedFt817Radio;

// Time that moves only when the protocol sleeps.
class FakeClock final : public Clock
{
public:
    [[nodiscard]] std::uint32_t now_ms() const noexcept override { return now; }
    void sleep_ms(std::uint32_t milliseconds) noexcept override
    {
        now += milliseconds + late_wake_ms;
        slept += milliseconds + late_wake_ms;
        late_wake_ms = 0U;
    }

    std::uint32_t now{1000U};
    std::uint32_t slept{};
    std::uint32_t late_wake_ms{};
};

[[nodiscard]] Ft817Configuration enabled_configuration(Ft817AudioPath path = Ft817AudioPath::data_jack_dig)
{
    Ft817Configuration configuration{};
    configuration.enabled = true;
    std::strcpy(configuration.port.data(), "COM13");
    configuration.audio_path = path;
    return configuration;
}

struct Rig
{
    explicit Rig(Ft817AudioPath path = Ft817AudioPath::data_jack_dig) : driver{radio, clock} { REQUIRE(driver.configure(enabled_configuration(path)).is_ok()); }

    SimulatedFt817Radio radio{};
    FakeClock clock{};
    YaesuFt817 driver;
};

constexpr std::uint8_t dig = 0x0AU;
constexpr std::uint8_t usb = 0x01U;

} // namespace

TEST_CASE("ft817: configuration is checked and an unconfigured owner does nothing", "[ft817]")
{
    SimulatedFt817Radio radio{};
    FakeClock clock{};
    YaesuFt817 driver{radio, clock};
    CHECK(driver.state() == RadioControlState::disabled);
    CHECK(driver.set_frequency(14100000U).is_ok()); // disabled: nothing is sent
    CHECK(radio.opcodes().empty());

    auto configuration = enabled_configuration();
    configuration.baud = 19200U;
    CHECK(driver.configure(configuration).code == StatusCode::invalid_configuration);
    configuration.baud = 4800U;
    configuration.port.fill('A');
    CHECK(driver.configure(configuration).code == StatusCode::invalid_configuration);

    for (const auto baud : {4800U, 9600U, 38400U})
    {
        configuration = enabled_configuration();
        configuration.baud = baud;
        CHECK(driver.configure(configuration).is_ok());
        CHECK(driver.state() == RadioControlState::disconnected);
    }
}

TEST_CASE("ft817: capabilities are split and VFO swap", "[ft817]")
{
    Rig rig{};
    const auto capabilities = rig.driver.capabilities();
    CHECK_FALSE(capabilities.antenna_tuner);
    CHECK(capabilities.split);
    CHECK_FALSE(capabilities.vfo_select);
    CHECK_FALSE(capabilities.vfo_readback);
    CHECK(capabilities.vfo_swap);
    CHECK(rig.driver.set_tuner(false).is_ok());
    CHECK(rig.driver.set_tuner(true).code == StatusCode::unavailable);
    CHECK(rig.driver.select_vfo(true).code == StatusCode::unavailable);
}

TEST_CASE("ft817: swap_vfo sends the toggle and claims nothing about the VFO", "[ft817]")
{
    Rig rig{};
    rig.radio.set_vfo_frequencies(7102000U, 10145500U);
    REQUIRE(rig.driver.swap_vfo().is_ok());
    CHECK(rig.radio.opcodes() == std::vector<std::uint8_t>{0x81U});
    CHECK(rig.radio.frequency_hz() == 10145500U);
    rig.radio.lose_next_swap();
    CHECK(rig.driver.swap_vfo().is_ok()); // the radio reports nothing: confirming is the caller's
    CHECK(rig.radio.frequency_hz() == 10145500U);
    CHECK_FALSE(rig.radio.wrote(0xBCU));
}

TEST_CASE("ft817: a swap waits for the retune acknowledgment, so the read-back that confirms it is answered", "[ft817]")
{
    // A VFO toggle retunes the radio, which ignores a command until it has retuned
    // (190 ms in the simulator, as on the bench). With a 100 ms wait the bench
    // FT-817 failed every parked scan's first read (2026-12-13).
    Rig rig{};
    rig.radio.set_vfo_frequencies(7102000U, 10145500U);
    REQUIRE(rig.driver.swap_vfo().is_ok());
    CHECK(rig.clock.slept >= 180U);
    std::uint64_t hertz{};
    REQUIRE(rig.driver.read_frequency(hertz).is_ok());
    CHECK(hertz == 10145500U);
    CHECK(rig.radio.ignored_while_retuning() == 0U);
}

TEST_CASE("ft817: a retune sends the BCD frequency and confirms it by reading it back", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_frequency(14234560U).is_ok());
    CHECK(rig.radio.frequency_hz() == 14234560U);
    CHECK(rig.radio.opens == 1U);
    CHECK(std::strcmp(rig.radio.device_seen, "COM13") == 0);
    CHECK(rig.radio.baud_seen == 4800U);
    CHECK(rig.radio.opcodes() == std::vector<std::uint8_t>{0x01U, 0x03U});

    std::uint64_t hertz{};
    REQUIRE(rig.driver.read_frequency(hertz).is_ok());
    CHECK(hertz == 14234560U);
}

TEST_CASE("ft817: a retune outside the supported range or resolution is refused before anything is sent", "[ft817]")
{
    Rig rig{};
    CHECK(rig.driver.set_frequency(1799990U).code == StatusCode::invalid_argument);
    CHECK(rig.driver.set_frequency(54000010U).code == StatusCode::invalid_argument);
    CHECK(rig.driver.set_frequency(14100005U).code == StatusCode::invalid_argument); // the radio tunes in 10 Hz steps
    CHECK(rig.radio.opcodes().empty());
    CHECK(rig.driver.set_frequency(1800000U).is_ok());
    CHECK(rig.driver.set_frequency(54000000U).is_ok());
}

TEST_CASE("ft817: a lost acknowledgment does not fail a retune the read-back confirms", "[ft817]")
{
    Rig rig{};
    rig.radio.lose_next_acknowledgment();
    CHECK(rig.driver.set_frequency(10136000U).is_ok());
    CHECK(rig.radio.frequency_hz() == 10136000U);
}

TEST_CASE("ft817: the next command waits for the retune acknowledgment the radio sends after it has retuned", "[ft817]")
{
    // The simulator acknowledges 190 ms late, as the bench radio does. A driver that
    // sent its read-back inside that window got no reply (found on the bench, 2026-11-29).
    Rig rig{};
    REQUIRE(rig.driver.set_frequency(10136000U).is_ok());
    CHECK(rig.clock.slept >= 180U);
    CHECK(rig.radio.opcodes() == std::vector<std::uint8_t>{0x01U, 0x03U});

    // An acknowledgment that never comes is bounded, and the read-back settles the result.
    rig.radio.lose_next_acknowledgment();
    const auto before = rig.clock.slept;
    REQUIRE(rig.driver.set_frequency(10138700U).is_ok());
    CHECK(rig.clock.slept - before <= 700U);
}

TEST_CASE("ft817: a retune the radio ignored is a failure, not a success", "[ft817]")
{
    Rig rig{};
    rig.radio.ignore_set_frequency();
    CHECK(rig.driver.set_frequency(10136000U).code == StatusCode::io_error);
    CHECK(rig.radio.frequency_hz() == 7184530U);
}

TEST_CASE("ft817: a silent radio times out after the reply deadline", "[ft817]")
{
    Rig rig{};
    rig.radio.answer_nothing();
    CHECK(rig.driver.set_frequency(10136000U).code == StatusCode::io_error);
    CHECK(rig.clock.slept >= 300U);

    rig.radio.answer_again();
    CHECK(rig.driver.set_frequency(10136000U).is_ok());
}

TEST_CASE("ft817: a stale byte on the line is discarded before a reply is read", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_frequency(7184530U).is_ok()); // open the port
    rig.radio.inject_stale_byte(0xF0U);
    std::uint64_t hertz{};
    REQUIRE(rig.driver.read_frequency(hertz).is_ok());
    CHECK(hertz == 7184530U);
}

TEST_CASE("ft817: upper sideband is the DIG mode on the DATA jack and USB on the microphone jack", "[ft817]")
{
    {
        Rig rig{Ft817AudioPath::data_jack_dig};
        REQUIRE(rig.driver.set_upper_sideband().is_ok());
        CHECK(rig.radio.mode() == dig);
    }
    {
        Rig rig{Ft817AudioPath::mic_usb};
        REQUIRE(rig.driver.set_upper_sideband().is_ok());
        CHECK(rig.radio.mode() == usb);
    }
}

TEST_CASE("ft817: the DATA jack needs the DIG menus set, and the mode is left alone when they are not", "[ft817]")
{
    // The bench radio held Menu 26 = RTTY, which shifts the frequency it reports by 2.12 kHz, so a tune
    // could never read back. It is reported by menu, before the mode changes.
    Rig rig{};
    rig.radio.set_eeprom(0x65U, 0x00U);
    CHECK(rig.driver.set_upper_sideband().code == StatusCode::unavailable);
    CHECK(rig.radio.mode() == 0x00U);
    CHECK_FALSE(rig.radio.wrote(0x07U));

    rig.radio.set_eeprom(0x65U, 0x80U);
    rig.radio.set_eeprom(0x6FU, 0x00U);
    rig.radio.set_eeprom(0x70U, 0x0AU); // DIG DISP not zero
    CHECK(rig.driver.set_upper_sideband().code == StatusCode::unavailable);
    rig.radio.set_eeprom(0x70U, 0x00U);
    rig.radio.set_eeprom(0x6EU, 0x07U); // DIG SHIFT not zero
    CHECK(rig.driver.set_upper_sideband().code == StatusCode::unavailable);
    rig.radio.set_eeprom(0x6EU, 0x00U);
    CHECK(rig.driver.set_upper_sideband().is_ok());

    // The microphone jack does not use the DIG menus.
    Rig microphone{Ft817AudioPath::mic_usb};
    microphone.radio.set_eeprom(0x65U, 0x00U);
    CHECK(microphone.driver.set_upper_sideband().is_ok());
}

TEST_CASE("ft817: key re-checks the DIG menus", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.set_eeprom(0x65U, 0x60U); // USER-L now
    CHECK(rig.driver.key().code == StatusCode::unavailable);
    CHECK_FALSE(rig.radio.wrote(0x08U));
}

TEST_CASE("ft817: a mode change the radio ignored is a failure", "[ft817]")
{
    Rig rig{};
    rig.radio.ignore_set_mode();
    CHECK(rig.driver.set_upper_sideband().code == StatusCode::io_error);
}

TEST_CASE("ft817: split is confirmed only by a change the radio accepted (00), from the opposite state", "[ft817]")
{
    Rig rig{};
    CHECK(rig.driver.set_split(false).is_ok()); // already simplex: 02 (00, now split), 82 (00), 82 (F0, stayed)
    CHECK_FALSE(rig.radio.split());
    CHECK(rig.driver.confirm_split(false).is_ok()); // the weak check: 82 answers F0
    CHECK(rig.driver.set_split(true).is_ok());      // 82 (F0, already simplex), 02 (00), 02 (F0)
    CHECK(rig.radio.split());
    CHECK(rig.radio.opcodes() == std::vector<std::uint8_t>{0x02U, 0x82U, 0x82U, 0x82U, 0x82U, 0x02U, 0x02U});
    CHECK(rig.driver.set_split(true).is_ok()); // already split: 82 (00), 02 (00), 02 (F0)
    CHECK(rig.radio.split());
    CHECK(rig.driver.set_split(false).is_ok());
    CHECK_FALSE(rig.radio.split());
    CHECK_FALSE(rig.radio.wrote(0xF7U)); // the transmit status says nothing about split in receive
}

TEST_CASE("ft817: a refused split (F0, the same answer as already) never confirms", "[ft817]")
{
    Rig rig{};
    rig.radio.refuse_split();
    CHECK(rig.driver.set_split(false).code == StatusCode::io_error); // simplex as it happens, but unproven
    CHECK(rig.driver.set_split(true).code == StatusCode::io_error);
    CHECK(rig.driver.confirm_split(false).is_ok()); // the weak check cannot tell: never a TX gate
    rig.radio.front_panel_split(true);
    CHECK(rig.driver.set_split(false).code == StatusCode::io_error);
    CHECK(rig.radio.split());
}

TEST_CASE("ft817: set_split with a lost answer is a failure", "[ft817]")
{
    Rig rig{};
    rig.radio.lose_next_acknowledgment(); // the opposite block's answer
    CHECK(rig.driver.set_split(false).code == StatusCode::io_error);
}

TEST_CASE("ft817: a confirmation finds a split the front panel changed, and only moves it toward the state expected", "[ft817]")
{
    Rig rig{};
    rig.radio.front_panel_split(true);
    CHECK(rig.driver.confirm_split(false).code == StatusCode::io_error); // 82 answered 00: it was split
    CHECK_FALSE(rig.radio.split());                                      // and asking left it simplex, not split
    CHECK(rig.driver.confirm_split(false).is_ok());
}

TEST_CASE("ft817: a split confirmation with no answer is a failure", "[ft817]")
{
    Rig rig{};
    rig.radio.answer_nothing();
    CHECK(rig.driver.confirm_split(false).code == StatusCode::io_error);
}

TEST_CASE("ft817: key unkeys before audio when the radio transmits split", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.front_panel_split(true);
    CHECK(rig.driver.key(std::chrono::milliseconds{0}).code == StatusCode::io_error);
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::fault);
}

TEST_CASE("ft817: a split the radio ignored is a failure", "[ft817]")
{
    Rig rig{};
    rig.radio.ignore_split();
    CHECK(rig.driver.set_split(true).code == StatusCode::io_error);
}

TEST_CASE("ft817: idle receive is confirmed by the transmit status", "[ft817]")
{
    Rig rig{};
    CHECK(rig.driver.confirm_idle_receive().is_ok());
    rig.radio.set_keyed();
    CHECK(rig.driver.confirm_idle_receive().code == StatusCode::unavailable);
}

TEST_CASE("ft817: key confirms RX, the data mode and the front antenna, then keys and reads TX back", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.forget_opcodes();

    REQUIRE(rig.driver.key(std::chrono::milliseconds{100}).is_ok());
    CHECK(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::transmitting);
    CHECK(rig.radio.opcodes() == std::vector<std::uint8_t>{0xF7U, 0x03U, 0xBBU, 0xBBU, 0xBBU, 0xBBU, 0xBBU, 0xBBU, 0xBBU, 0x08U, 0xF7U});
    CHECK(rig.clock.slept >= 100U);
    CHECK_FALSE(rig.radio.wrote(0xBCU)); // never an EEPROM write

    REQUIRE(rig.driver.unkey().is_ok());
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::receive);
    CHECK_FALSE(rig.radio.wrote(0xBCU));
}

TEST_CASE("ft817: key is refused outside the data mode and nothing is sent that keys", "[ft817]")
{
    Rig rig{};
    // The radio is on LSB, as the bench radio was.
    CHECK(rig.driver.key().code == StatusCode::unavailable);
    CHECK_FALSE(rig.radio.wrote(0x08U));
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::fault);
}

TEST_CASE("ft817: key rejects invalid settle durations before any radio operation", "[ft817]")
{
    for (const auto settle : {std::chrono::milliseconds{-1}, std::chrono::milliseconds::min(),
                              std::chrono::milliseconds{300000}, std::chrono::milliseconds{4294967296LL},
                              std::chrono::milliseconds::max()})
    {
        Rig rig{};
        CHECK(rig.driver.key(settle).code == StatusCode::invalid_argument);
        CHECK(rig.radio.opcodes().empty());
        CHECK_FALSE(rig.radio.transmitting());
        CHECK(rig.clock.slept == 0U);
        CHECK(rig.driver.state() == RadioControlState::disconnected);
    }
}

TEST_CASE("ft817: key settling uses the remaining transmit budget across clock wrap", "[ft817]")
{
    for (const auto settle_ms : {299949, 299950})
    {
        Rig rig{};
        REQUIRE(rig.driver.set_upper_sideband().is_ok());
        rig.clock.now = 0xFFFFFFF0U;
        rig.clock.slept = 0U;
        rig.radio.delay_next_transmit_status(rig.clock.now, 50U);

        const auto keyed = rig.driver.key(std::chrono::milliseconds{settle_ms});
        if (settle_ms == 299949)
        {
            REQUIRE(keyed.is_ok());
            CHECK(rig.clock.slept == 299949U);
            CHECK(rig.radio.transmitting());
            CHECK_FALSE(rig.driver.transmit_expired());
            CHECK(rig.driver.key(std::chrono::milliseconds{0}).code == StatusCode::busy);
            ++rig.clock.now;
            CHECK(rig.driver.transmit_expired());
            REQUIRE(rig.driver.unkey().is_ok());
        }
        else
        {
            CHECK(keyed.code == StatusCode::timeout);
            CHECK(rig.clock.slept == 0U);
            CHECK(rig.driver.state() == RadioControlState::fault);
            CHECK(rig.radio.wrote(0x88U));
            CHECK_FALSE(rig.driver.transmit_expired());
        }
        CHECK_FALSE(rig.radio.transmitting());
    }
}

TEST_CASE("ft817: a late settle wake releases transmit before returning", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.forget_opcodes();
    rig.clock.late_wake_ms = 300000U;

    CHECK(rig.driver.key(std::chrono::milliseconds{100}).code == StatusCode::timeout);
    CHECK(rig.radio.wrote(0x08U));
    CHECK(rig.radio.wrote(0x88U));
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::fault);
}

TEST_CASE("ft817: key is refused while the antenna for the band is REAR, and allowed when not required", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.set_eeprom(0x7AU, 0x33U); // HF bit set: REAR
    CHECK(rig.driver.key().code == StatusCode::unavailable);
    CHECK_FALSE(rig.radio.wrote(0x08U));

    auto configuration = enabled_configuration();
    configuration.require_front_antenna = false;
    SimulatedFt817Radio radio{};
    radio.set_eeprom(0x7AU, 0x33U);
    FakeClock clock{};
    YaesuFt817 relaxed{radio, clock};
    REQUIRE(relaxed.configure(configuration).is_ok());
    REQUIRE(relaxed.set_upper_sideband().is_ok());
    CHECK(relaxed.key().is_ok());
    CHECK(relaxed.unkey().is_ok());
}

TEST_CASE("ft817: the antenna bit that counts is the band's own", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.set_eeprom(0x7AU, 0x32U); // 6 m, 2 m and 70 cm REAR, HF front: the bench radio
    CHECK(rig.driver.key().is_ok());
    CHECK(rig.driver.unkey().is_ok());

    REQUIRE(rig.driver.set_frequency(50313000U).is_ok()); // 6 m: REAR
    CHECK(rig.driver.key().code == StatusCode::unavailable);
}

TEST_CASE("ft817: key refuses a frequency outside the bands it keys on", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.set_front_panel_frequency(144200000U);
    CHECK(rig.driver.key().code == StatusCode::invalid_argument);
    CHECK_FALSE(rig.radio.wrote(0x08U));
}

TEST_CASE("ft817: a TX the radio does not confirm is released and reported", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    rig.radio.ignore_ptt_on();
    CHECK(rig.driver.key().code == StatusCode::io_error);
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::fault);
    CHECK(rig.radio.wrote(0x88U)); // the owner released what it may have started
}

TEST_CASE("ft817: an unkey the radio does not confirm keeps the owner inhibited and is retryable", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    REQUIRE(rig.driver.key().is_ok());

    rig.radio.ignore_ptt_off();
    CHECK(rig.driver.unkey().code == StatusCode::io_error);
    CHECK(rig.driver.state() == RadioControlState::unknown);
    CHECK(rig.driver.key().code == StatusCode::busy);
    CHECK(rig.driver.set_frequency(10136000U).code == StatusCode::busy); // never retune a radio that may be keyed

    rig.radio.answer_nothing();
    CHECK(rig.driver.unkey().code == StatusCode::io_error); // a missing reply never claims RX
    rig.radio.answer_again();

    rig.radio.obey_ptt_off();
    REQUIRE(rig.driver.unkey().is_ok());
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::receive);
}

TEST_CASE("ft817: force_unkey releases a radio left keyed by an earlier run", "[ft817]")
{
    Rig rig{};
    rig.radio.set_keyed();
    REQUIRE(rig.driver.force_unkey().is_ok());
    CHECK_FALSE(rig.radio.transmitting());
    CHECK(rig.driver.state() == RadioControlState::receive);
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    CHECK(rig.driver.key().is_ok());
    CHECK(rig.driver.unkey().is_ok());
}

TEST_CASE("ft817: force_unkey that cannot confirm RX leaves the owner refusing to key", "[ft817]")
{
    Rig rig{};
    rig.radio.set_keyed();
    rig.radio.ignore_ptt_off();
    CHECK(rig.driver.force_unkey().code == StatusCode::io_error);
    CHECK(rig.driver.state() == RadioControlState::unknown);
    CHECK(rig.driver.key().code == StatusCode::busy);
}

TEST_CASE("ft817: the software TX limit expires after five minutes", "[ft817]")
{
    Rig rig{};
    REQUIRE(rig.driver.set_upper_sideband().is_ok());
    REQUIRE(rig.driver.key().is_ok());
    CHECK_FALSE(rig.driver.transmit_expired());
    rig.clock.now += 299000U;
    CHECK_FALSE(rig.driver.transmit_expired());
    rig.clock.now += 1000U;
    CHECK(rig.driver.transmit_expired());
    REQUIRE(rig.driver.unkey().is_ok());
    CHECK_FALSE(rig.driver.transmit_expired());
}

TEST_CASE("ft817: the menu settings are decoded from the EEPROM bytes the bench radio held", "[ft817]")
{
    Rig rig{};
    Ft817Settings settings{};
    rig.radio.set_eeprom(0x65U, 0x00U); // the bench radio held RTTY
    REQUIRE(rig.driver.read_settings(settings).is_ok());
    CHECK(settings.cat_baud == 4800U);
    CHECK(settings.dig_mode == 0U); // RTTY
    CHECK(settings.apo_hours == 0U);
    CHECK(settings.tx_timeout_minutes == 0U);
    CHECK(settings.dig_mic == 50U);
    CHECK(settings.dig_shift_raw == 0U);
    CHECK(settings.dig_disp_raw == 0U);
    CHECK(settings.tx_power == 0U); // high
    CHECK(settings.antenna_rear_bands == 0x32U);
    CHECK((settings.antenna_rear_bands & YaesuFt817::antenna_band_bit(7184530U)) == 0U);

    rig.radio.set_eeprom(0x64U, 0x80U);
    rig.radio.set_eeprom(0x65U, 0x8BU); // USER-U, APO 3 hours
    rig.radio.set_eeprom(0x66U, 0x03U);
    rig.radio.set_eeprom(0x79U, 0x03U); // L1
    REQUIRE(rig.driver.read_settings(settings).is_ok());
    CHECK(settings.cat_baud == 38400U);
    CHECK(settings.dig_mode == 4U);
    CHECK(settings.apo_hours == 3U);
    CHECK(settings.tx_timeout_minutes == 3U);
    CHECK(settings.tx_power == 3U);
}

TEST_CASE("ft817: reading the settings never changes the radio", "[ft817]")
{
    Rig rig{};
    Ft817Settings settings{};
    REQUIRE(rig.driver.read_settings(settings).is_ok());
    for (const auto opcode : rig.radio.opcodes())
    {
        CHECK(opcode == 0xBBU);
    }
}

TEST_CASE("ft817: the antenna mask of a band", "[ft817]")
{
    CHECK(YaesuFt817::antenna_band_bit(1800000U) == 0x01U);
    CHECK(YaesuFt817::antenna_band_bit(30000000U) == 0x01U);
    CHECK(YaesuFt817::antenna_band_bit(30000010U) == 0x02U);
    CHECK(YaesuFt817::antenna_band_bit(54000000U) == 0x02U);
    CHECK(YaesuFt817::antenna_band_bit(144200000U) == 0U);
    CHECK(YaesuFt817::antenna_band_bit(1000000U) == 0U);
}

TEST_CASE("ft817: ChannelControl scans simplex and tunes and keys a channel", "[ft817][channel]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{.use_tuner = true}}; // no tuner: the request is ignored

    REQUIRE(control.prepare_scan(0U).is_ok());
    REQUIRE(control.tune(7102000U).is_ok());
    CHECK(rig.radio.frequency_hz() == 7102000U);
    CHECK(rig.radio.mode() == dig);

    REQUIRE(control.prepare_key(7102000U).is_ok());
    REQUIRE(rig.driver.key().is_ok());
    REQUIRE(rig.driver.unkey().is_ok());
    REQUIRE(control.restore_scan_receive().is_ok());
    REQUIRE(control.end_scan(false).is_ok());
    CHECK_FALSE(rig.radio.transmitting());
    CHECK_FALSE(control.tuner_may_be_inline());
}

TEST_CASE("ft817: ChannelControl refuses to key a channel the radio is not on", "[ft817][channel]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};
    REQUIRE(control.tune(7102000U).is_ok());
    rig.radio.set_front_panel_frequency(7103000U);
    CHECK(control.prepare_key(7102000U).code == StatusCode::invalid_argument);
}

// The parked scan over a radio that can only swap VFOs. The roles are the
// scanning VFO and the other one, by index in the simulator; nothing here, or
// in the code, says which is A.
namespace
{

constexpr std::uint64_t park_hz = 10145500U;
constexpr std::uint64_t scan_hz = 14109000U;

// The scanning VFO holds `dial` and the other one the park.
void check_parked(const SimulatedFt817Radio& radio, std::uint64_t dial)
{
    CHECK(radio.frequency_hz() == dial);
    CHECK(radio.vfo_hz(1U - radio.selected_vfo()) == park_hz);
    CHECK(radio.split());
}

} // namespace

TEST_CASE("ft817: a parked scan establishes its VFO roles, transmits on the scanned channel and restores the park", "[ft817][channel][park]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};

    REQUIRE(control.prepare_scan(park_hz).is_ok());
    check_parked(rig.radio, 7184530U);
    CHECK(control.park_hz() == park_hz);

    REQUIRE(control.tune(scan_hz).is_ok());
    check_parked(rig.radio, scan_hz);
    CHECK(rig.radio.transmit_hz() == park_hz); // split: TX would leave on the park

    REQUIRE(control.prepare_key(scan_hz).is_ok());
    CHECK_FALSE(rig.radio.split());
    CHECK(rig.radio.transmit_hz() == scan_hz);
    REQUIRE(rig.driver.key(std::chrono::milliseconds{0}).is_ok());
    CHECK(rig.radio.transmitting());
    REQUIRE(rig.driver.unkey().is_ok());

    REQUIRE(control.restore_scan_receive().is_ok());
    check_parked(rig.radio, scan_hz);

    REQUIRE(control.end_scan(false).is_ok());
    CHECK_FALSE(rig.radio.split());
    CHECK_FALSE(control.scanning());
    CHECK_FALSE(rig.radio.wrote(0xBCU)); // never an EEPROM write
    CHECK(rig.radio.ignored_while_retuning() == 0U); // nothing sent while a swap or retune was settling
}

TEST_CASE("ft817: the roles are established from whichever VFO is selected, and from equal frequencies", "[ft817][channel][park]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};

    SECTION("The other VFO selected")
    {
        rig.radio.front_panel_swap();
        REQUIRE(control.prepare_scan(park_hz).is_ok());
        check_parked(rig.radio, 14070000U);
    }
    SECTION("Both VFOs on the same frequency")
    {
        rig.radio.set_vfo_frequencies(7102000U, 7102000U);
        REQUIRE(control.prepare_scan(park_hz).is_ok());
        check_parked(rig.radio, 7102000U);
    }
    SECTION("The selected VFO already on the park: it becomes the parked one")
    {
        rig.radio.set_vfo_frequencies(park_hz, 7102000U);
        REQUIRE(control.prepare_scan(park_hz).is_ok());
        check_parked(rig.radio, 7102000U);
        CHECK(rig.radio.selected_vfo() == 1U);
    }
    SECTION("A lost swap with both VFOs equal still ends in confirmed roles")
    {
        rig.radio.set_vfo_frequencies(7102000U, 7102000U);
        rig.radio.lose_next_swap(); // the park lands on the dial's VFO
        REQUIRE(control.prepare_scan(park_hz).is_ok());
        check_parked(rig.radio, 7102000U);
    }
    REQUIRE(control.end_scan(false).is_ok());
}

TEST_CASE("ft817: roles that cannot be confirmed are refused, never guessed, and a new prepare recovers", "[ft817][channel][park]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};

    SECTION("Both VFOs on the park")
    {
        rig.radio.set_vfo_frequencies(park_hz, park_hz);
        CHECK(control.prepare_scan(park_hz).code == StatusCode::invalid_argument);
    }
    SECTION("One lost swap: told apart by a second swap, so nothing is written on the dial's VFO")
    {
        rig.radio.lose_next_swap();
        REQUIRE(control.prepare_scan(park_hz).is_ok());
        check_parked(rig.radio, 7184530U);
    }
    SECTION("Two lost swaps in a row: the park lands on the dial's VFO, the round trip refuses, and a new prepare recovers")
    {
        rig.radio.lose_next_swaps(2U);
        CHECK(control.prepare_scan(park_hz).code == StatusCode::invalid_argument);
        CHECK(control.scanning()); // the cleanup obligation stays
        REQUIRE(control.end_scan(true).is_ok());
        CHECK_FALSE(rig.radio.split());
        REQUIRE(control.prepare_scan(park_hz).is_ok()); // from what the radio now reports
        check_parked(rig.radio, 14070000U);
    }
    SECTION("No answer to a frequency read during the swaps")
    {
        rig.radio.answer_nothing();
        CHECK_FALSE(control.prepare_scan(park_hz).is_ok());
        rig.radio.answer_again();
    }
    CHECK_FALSE(rig.radio.transmitting());
    REQUIRE(control.end_scan(true).is_ok());
}

TEST_CASE("ft817: front-panel changes during a parked scan stop it before a write or a key", "[ft817][channel][park]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};
    REQUIRE(control.prepare_scan(park_hz).is_ok());
    REQUIRE(control.tune(scan_hz).is_ok());

    SECTION("A swap: the next tune finds the park and writes nothing")
    {
        rig.radio.front_panel_swap();
        rig.radio.forget_opcodes();
        CHECK(control.tune(7102000U).code == StatusCode::invalid_argument);
        CHECK_FALSE(rig.radio.wrote(0x01U));
        CHECK(rig.radio.frequency_hz() == park_hz);
        CHECK(control.prepare_key(scan_hz).code == StatusCode::invalid_argument); // the park is not the channel
    }
    SECTION("Split turned off: the next tune notices")
    {
        rig.radio.front_panel_split(false);
        CHECK(control.tune(7102000U).code == StatusCode::io_error);
    }
    SECTION("Split that will not turn off: no key")
    {
        rig.radio.ignore_split();
        CHECK(control.prepare_key(scan_hz).code == StatusCode::io_error);
    }
    CHECK_FALSE(rig.radio.transmitting());
    static_cast<void>(control.end_scan(true)); // with split ignored it cannot finish; the point is no TX
}

TEST_CASE("ft817: a parked scan refuses the park as a channel", "[ft817][channel][park]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};
    REQUIRE(control.prepare_scan(park_hz).is_ok());
    CHECK(control.tune(park_hz).code == StatusCode::invalid_argument);
    REQUIRE(control.end_scan(false).is_ok());
}

TEST_CASE("ft817: a refused split-off keeps a parked scan from keying: no 08 is sent", "[ft817][channel][park][review]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};
    REQUIRE(control.prepare_scan(park_hz).is_ok());
    REQUIRE(control.tune(scan_hz).is_ok());
    rig.radio.refuse_split(); // F0 for 02 and 82, as "already" would be
    rig.radio.forget_opcodes();

    CHECK(control.prepare_key(scan_hz).code == StatusCode::io_error);
    CHECK(rig.radio.split()); // still split, and known not to be confirmed simplex
    CHECK_FALSE(rig.radio.wrote(0x08U));
    CHECK_FALSE(rig.radio.transmitting());

    // Refused while restoring after a TX: split on is not claimed either.
    rig.radio.accept_split();
    REQUIRE(control.prepare_key(scan_hz).is_ok());
    REQUIRE(rig.driver.key(std::chrono::milliseconds{0}).is_ok());
    REQUIRE(rig.driver.unkey().is_ok());
    rig.radio.refuse_split();
    CHECK(control.restore_scan_receive().code == StatusCode::io_error);
    rig.radio.accept_split();
    REQUIRE(control.end_scan(false).is_ok());
    CHECK_FALSE(rig.radio.split());
}

TEST_CASE("ft817: a refused split during prepare leaves the scan unprepared", "[ft817][channel][park][review]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};
    rig.radio.refuse_split();
    CHECK(control.prepare_scan(park_hz).code == StatusCode::io_error);
    CHECK(control.tune(scan_hz).code == StatusCode::unavailable); // not prepared
    rig.radio.accept_split();
    REQUIRE(control.end_scan(false).is_ok());
}

TEST_CASE("ft817: the parked VFO takes no part in a transmission, so a front-panel A=B or retune of it is left alone", "[ft817][channel][park]")
{
    Rig rig{};
    ChannelControl control{rig.driver, ChannelControlConfiguration{}};
    REQUIRE(control.prepare_scan(park_hz).is_ok());
    REQUIRE(control.tune(scan_hz).is_ok());

    SECTION("A=B: the other VFO now holds a fixed frequency, the one scanned at that moment")
    {
        rig.radio.front_panel_a_equals_b();
    }
    SECTION("The other VFO retuned")
    {
        rig.radio.front_panel_retune_other(21074000U);
    }
    const std::uint64_t other_hz = rig.radio.vfo_hz(1U - rig.radio.selected_vfo());
    REQUIRE(control.tune(7102000U).is_ok());

    rig.radio.forget_opcodes();
    REQUIRE(control.prepare_key(7102000U).is_ok());
    CHECK_FALSE(rig.radio.split());
    CHECK(rig.radio.transmit_hz() == 7102000U); // split off: the scanned channel transmits
    REQUIRE(rig.driver.key(std::chrono::milliseconds{0}).is_ok());
    REQUIRE(rig.driver.unkey().is_ok());
    REQUIRE(control.restore_scan_receive().is_ok());
    CHECK_FALSE(rig.radio.wrote(0x81U)); // no swap at either TX boundary
    CHECK_FALSE(rig.radio.wrote(0x01U)); // nothing written to either VFO
    CHECK(rig.radio.split());
    CHECK(rig.radio.frequency_hz() == 7102000U);
    CHECK(rig.radio.transmit_hz() == other_hz); // still a fixed frequency; actual relay behavior needs a bench test
    REQUIRE(control.tune(14109000U).is_ok());
    CHECK(rig.radio.transmit_hz() == other_hz);
    REQUIRE(control.end_scan(false).is_ok());
}
