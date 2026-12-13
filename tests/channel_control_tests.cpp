// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// ChannelControl over a real IcomCiv and a simulated IC-9100: the scan, key
// and restore steps a station takes. The scenarios are modem-terminal's
// radio-module policy tests (tests/modules/radio/icom/radio_module_tests.cpp
// at 1ebbdd7), run synchronously here; the module's threading, cancellation
// and budget tests stay in modem-terminal. Added: capabilities a radio lacks.
#include "radio_control/channel_control.hpp"
#include "radio_control/icom/icom_civ.hpp"
#include "simulated_icom_radio.hpp"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>

namespace
{

using radio_control::Capabilities;
using radio_control::ChannelControl;
using radio_control::Clock;
using radio_control::IcomCiv;
using radio_control::IcomCivConfiguration;
using radio_control::Radio;
using radio_control::RadioControlState;
using radio_control::Status;
using radio_control::StatusCode;
using radio_control_tests::SimulatedIcomRadio;

constexpr std::uint64_t park = 10'145'500U;
constexpr std::uint64_t channel = 14'109'000U;

class FakeClock final : public Clock
{
public:
    [[nodiscard]] std::uint32_t now_ms() const noexcept override { return now; }
    void sleep_ms(std::uint32_t milliseconds) noexcept override { now += milliseconds; }
    std::uint32_t now{1000U};
};

// An IcomCiv on the simulated radio, opened and proven in receive.
struct Bench
{
    SimulatedIcomRadio radio{};
    FakeClock clock{};
    IcomCiv civ{radio, clock};

    Bench()
    {
        IcomCivConfiguration configuration{};
        configuration.enabled = true;
        configuration.port = {{'s', 'i', 'm'}};
        REQUIRE(civ.configure(configuration).is_ok());
        REQUIRE(civ.force_unkey().is_ok());
    }
};

// A radio reporting fewer capabilities than CI-V has, over the same IcomCiv.
class LimitedRadio final : public Radio
{
public:
    LimitedRadio(Radio& inner, Capabilities capabilities) noexcept : mInner{inner}, mCapabilities{capabilities} {}
    [[nodiscard]] Capabilities capabilities() const noexcept override { return mCapabilities; }
    [[nodiscard]] Status force_unkey() noexcept override { return mInner.force_unkey(); }
    [[nodiscard]] Status key(std::chrono::milliseconds settle) noexcept override { return mInner.key(settle); }
    [[nodiscard]] Status unkey() noexcept override { return mInner.unkey(); }
    [[nodiscard]] bool transmit_expired() const noexcept override { return mInner.transmit_expired(); }
    [[nodiscard]] RadioControlState state() const noexcept override { return mInner.state(); }
    [[nodiscard]] Status set_frequency(std::uint64_t hertz) noexcept override { return mInner.set_frequency(hertz); }
    [[nodiscard]] Status read_frequency(std::uint64_t& hertz) noexcept override { return mInner.read_frequency(hertz); }
    [[nodiscard]] Status set_upper_sideband() noexcept override { return mInner.set_upper_sideband(); }
    [[nodiscard]] Status set_tuner(bool in_line) noexcept override
    {
        ++tuner_calls;
        return mInner.set_tuner(in_line);
    }
    [[nodiscard]] Status select_vfo(bool vfo_b) noexcept override { return mInner.select_vfo(vfo_b); }
    [[nodiscard]] Status swap_vfo() noexcept override { return mInner.swap_vfo(); }
    [[nodiscard]] Status set_split(bool split) noexcept override
    {
        ++split_calls;
        return mInner.set_split(split);
    }
    [[nodiscard]] Status confirm_split(bool split) noexcept override { return mInner.confirm_split(split); }
    [[nodiscard]] Status confirm_idle_receive() noexcept override { return mInner.confirm_idle_receive(); }

    unsigned tuner_calls{};
    unsigned split_calls{};

private:
    Radio& mInner;
    Capabilities mCapabilities;
};

} // namespace

TEST_CASE("A parked scan transmits on the receive channel with the tuner in line", "[channel-control]")
{
    Bench bench{};
    ChannelControl control{bench.civ, {.use_tuner = true}};
    bench.radio.recall_tuner_on_tune();

    REQUIRE(control.prepare_scan(park).is_ok());
    CHECK(bench.radio.split());
    CHECK(bench.radio.vfo_b_hz() == park);
    CHECK(control.scanning());
    CHECK(control.park_hz() == park);

    REQUIRE(control.tune(channel).is_ok());
    CHECK(bench.radio.frequency_hz() == channel);
    CHECK(bench.radio.vfo_b_hz() == park);
    CHECK_FALSE(bench.radio.tuner_inline()); // the band's recalled setting is bypassed

    REQUIRE(control.prepare_key(channel).is_ok());
    CHECK_FALSE(bench.radio.split());
    CHECK(bench.radio.tuner_inline());
    REQUIRE(bench.civ.key(std::chrono::milliseconds{0}).is_ok());
    CHECK(bench.radio.transmitting());
    CHECK(bench.radio.last_tx_hz() == channel);

    REQUIRE(control.recover_receive(false).is_ok());
    REQUIRE(control.restore_scan_receive().is_ok());
    CHECK_FALSE(bench.radio.transmitting());
    CHECK(bench.radio.split());
    CHECK_FALSE(bench.radio.tuner_inline());
    CHECK(bench.radio.vfo_b_hz() == park);

    REQUIRE(control.end_scan(false).is_ok());
    CHECK_FALSE(bench.radio.split());
    CHECK_FALSE(bench.radio.tuner_inline());
    CHECK_FALSE(control.scanning());
}

TEST_CASE("An unconfirmable VFO or simplex keeps the radio from keying", "[channel-control]")
{
    Bench bench{};
    ChannelControl control{bench.civ, {}};

    SECTION("B select acknowledges without actually switching VFO")
    {
        bench.radio.ignore_next_vfo_b_select();
        CHECK(control.prepare_scan(park).code == StatusCode::invalid_argument);
        CHECK(control.scanning()); // the cleanup obligation stays
    }
    SECTION("The current dial alone is insufficient when simplex is not confirmed")
    {
        REQUIRE(control.tune(channel).is_ok());
        bench.radio.set_front_panel_split(true);
        bench.radio.fail_next_split_readback();
        CHECK_FALSE(control.prepare_key(channel).is_ok());
    }
    CHECK_FALSE(bench.radio.transmitting());
    CHECK(bench.radio.last_tx_hz() == 0U);
    CHECK(control.end_scan(true).is_ok());
    CHECK_FALSE(bench.radio.split());
    CHECK_FALSE(control.scanning());
}

TEST_CASE("A key needs the tuner's read-back, and a failed restore must be ended", "[channel-control]")
{
    Bench bench{};
    ChannelControl control{bench.civ, {.use_tuner = true}};
    REQUIRE(control.prepare_scan(park).is_ok());
    REQUIRE(control.tune(channel).is_ok());

    SECTION("A failed tuner confirmation blocks PTT")
    {
        bench.radio.fail_next_tuner_readback();
        CHECK_FALSE(control.prepare_key(channel).is_ok());
        CHECK(control.tuner_may_be_inline());
        CHECK_FALSE(bench.radio.transmitting());
        CHECK(bench.radio.last_tx_hz() == 0U);
    }
    SECTION("A failed split restoration leaves the scan to be ended")
    {
        REQUIRE(control.prepare_key(channel).is_ok());
        REQUIRE(bench.civ.key(std::chrono::milliseconds{0}).is_ok());
        REQUIRE(control.recover_receive(false).is_ok());
        bench.radio.fail_next_split_readback();
        CHECK_FALSE(control.restore_scan_receive().is_ok());
        CHECK_FALSE(bench.radio.transmitting());
        CHECK_FALSE(bench.radio.tuner_inline());
    }
    REQUIRE(control.end_scan(false).is_ok());
    CHECK_FALSE(bench.radio.split());
    CHECK_FALSE(bench.radio.tuner_inline());
    CHECK_FALSE(bench.radio.transmitting());
}

TEST_CASE("A key on a channel the radio has left is refused without transmitting", "[channel-control]")
{
    Bench bench{};
    ChannelControl control{bench.civ, {}};
    REQUIRE(control.tune(channel).is_ok());
    bench.radio.set_front_panel_frequency(7'102'000U); // the operator turned the dial
    CHECK(control.prepare_key(channel).code == StatusCode::invalid_argument);
    CHECK_FALSE(bench.radio.transmitting());
    CHECK_FALSE(control.tuner_may_be_inline());
}

TEST_CASE("Scan steps refuse what the scan does not allow", "[channel-control]")
{
    Bench bench{};
    ChannelControl control{bench.civ, {}};

    REQUIRE(control.prepare_scan(park).is_ok());
    CHECK(control.prepare_scan(park).code == StatusCode::invalid_configuration); // one policy at a time
    CHECK(control.tune(park).code == StatusCode::invalid_argument);              // the park is not a channel
    REQUIRE(control.end_scan(false).is_ok());

    // Without a park the radio stays simplex and no VFO is touched.
    REQUIRE(control.prepare_scan(0U).is_ok());
    REQUIRE(control.tune(channel).is_ok());
    CHECK_FALSE(bench.radio.split());
    REQUIRE(control.prepare_key(channel).is_ok());
    REQUIRE(control.end_scan(false).is_ok());
}

TEST_CASE("Capabilities a radio lacks are never used", "[channel-control]")
{
    Bench bench{};

    SECTION("No split or VFO select: no park, and split is never sent")
    {
        LimitedRadio radio{bench.civ, {.antenna_tuner = true}};
        ChannelControl control{radio, {}};
        CHECK(control.prepare_scan(park).code == StatusCode::invalid_configuration);
        CHECK_FALSE(control.scanning());
        REQUIRE(control.prepare_scan(0U).is_ok());
        REQUIRE(control.tune(channel).is_ok());
        REQUIRE(control.prepare_key(channel).is_ok());
        REQUIRE(control.end_scan(false).is_ok());
        CHECK(radio.split_calls == 0U);
    }
    SECTION("No antenna tuner: use_tuner is ignored")
    {
        LimitedRadio radio{bench.civ, {.split = true, .vfo_select = true}};
        ChannelControl control{radio, {.use_tuner = true}};
        REQUIRE(control.prepare_scan(park).is_ok());
        REQUIRE(control.tune(channel).is_ok());
        REQUIRE(control.prepare_key(channel).is_ok());
        REQUIRE(control.end_scan(false).is_ok());
        CHECK(radio.tuner_calls == 0U);
        CHECK(bench.radio.tuner_writes() == 0U);
    }
}
