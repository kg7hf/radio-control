// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// The Icom CI-V protocol against an injected fake serial link and a fake
// clock. No device opens and no test waits in real time; bytes and
// TX-authority semantics are asserted exactly. Moved from modem-terminal's
// tests/shared/radio/civ_tests.cpp at ab01ecb, with tests added for the
// tuner and split read-backs.
#include "radio_control/icom/icom_civ.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string>
#include <vector>

namespace
{

using radio_control::Clock;
using radio_control::IcomCiv;
using radio_control::IcomCivConfiguration;
using radio_control::RadioControlState;
using radio_control::Result;
using radio_control::SerialLink;
using radio_control::Status;
using radio_control::StatusCode;

// Time that moves only when the protocol sleeps, so reply timeouts and the
// settle delay take no real time.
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

[[nodiscard]] std::vector<std::byte> bytes_of(std::initializer_list<unsigned> values)
{
    std::vector<std::byte> result{};
    result.reserve(values.size());
    for (const auto value : values)
    {
        result.push_back(static_cast<std::byte>(value));
    }
    return result;
}

// A command frame as the controller sends it: FE FE 7C E0 <body> FD.
[[nodiscard]] std::vector<std::byte> command_frame(std::initializer_list<unsigned> body)
{
    auto result = bytes_of({0xFEU, 0xFEU, 0x7CU, 0xE0U});
    for (const auto value : body)
    {
        result.push_back(static_cast<std::byte>(value));
    }
    result.push_back(std::byte{0xFD});
    return result;
}

// A radio reply frame: FE FE E0 7C <payload> FD.
[[nodiscard]] std::vector<std::byte> reply_frame(std::initializer_list<unsigned> payload)
{
    auto result = bytes_of({0xFEU, 0xFEU, 0xE0U, 0x7CU});
    for (const auto value : payload)
    {
        result.push_back(static_cast<std::byte>(value));
    }
    result.push_back(std::byte{0xFD});
    return result;
}

[[nodiscard]] std::vector<std::byte> acknowledgment()
{
    return reply_frame({0xFBU});
}

// One scripted transaction: the exact framed command expected on the wire and
// the framed reply to arm AFTER that write. Replies are never queued before
// the command: the real stale-input drain would discard them.
struct Exchange
{
    std::vector<std::byte> expect{};
    std::vector<std::byte> reply{};
    std::uint32_t elapsed_ms{};
};

class FakeSerialLink final : public SerialLink
{
public:
    [[nodiscard]] Status open(const char* device, std::uint32_t baud) noexcept override
    {
        ++opens;
        device_seen = device == nullptr ? std::string{} : std::string{device};
        baud_seen = baud;
        if (!open_result.is_ok())
        {
            return open_result;
        }
        opened = true;
        return Status::success();
    }

    [[nodiscard]] bool is_open() const noexcept override { return opened; }

    [[nodiscard]] Result<std::size_t> read_available(std::span<std::byte> output) noexcept override
    {
        // Nonblocking: 0..output.size() immediately available bytes.
        const auto count = std::min(pending.size(), output.size());
        std::copy_n(pending.begin(), count, output.begin());
        pending.erase(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(count));
        return count;
    }

    [[nodiscard]] Status close_checked() noexcept override
    {
        ++closes;
        if (!close_result.is_ok())
        {
            return close_result; // the fake stays open: the owner retries close alone
        }
        opened = false;
        return Status::success();
    }

    [[nodiscard]] Status write_all(std::span<const std::byte> bytes) noexcept override
    {
        writes.emplace_back(bytes.begin(), bytes.end());
        // The CI-V interface echoes every command; the parser must skip it.
        pending.insert(pending.end(), bytes.begin(), bytes.end());
        if (next < script.size())
        {
            const auto& step = script[next++];
            if (clock != nullptr)
            {
                clock->now += step.elapsed_ms;
            }
            if (!step.expect.empty() && !std::ranges::equal(step.expect, writes.back()))
            {
                mismatched = true;
            }
            pending.insert(pending.end(), step.reply.begin(), step.reply.end());
        }
        return Status::success();
    }

    std::vector<Exchange> script{};
    std::vector<std::vector<std::byte>> writes{};
    std::vector<std::byte> pending{};
    std::string device_seen{};
    std::uint32_t baud_seen{};
    std::size_t next{};
    unsigned opens{};
    unsigned closes{};
    bool opened{};
    bool mismatched{};
    Status open_result{};
    Status close_result{};
    FakeClock* clock{};
};

[[nodiscard]] IcomCivConfiguration enabled_configuration()
{
    IcomCivConfiguration configuration{};
    configuration.enabled = true;
    // An obviously fake endpoint: no test may depend on the production default.
    configuration.port.fill('\0');
    constexpr char endpoint[] = "fake-civ";
    std::copy_n(endpoint, sizeof(endpoint), configuration.port.begin());
    return configuration;
}

// Scripted transactions that take a fresh radio through a confirmed key().
// The snapshotted mode/filter/input values are DISTINCT from what key()
// writes, so a later restore provably writes the saved values back rather
// than re-writing the already-current ones.
void script_key(FakeSerialLink& fake)
{
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
    fake.script.push_back({command_frame({0x1AU, 0x06U}), reply_frame({0x1AU, 0x06U, 0x00U, 0x02U})});
    fake.script.push_back({command_frame({0x1AU, 0x05U, 0x00U, 0x57U}), reply_frame({0x1AU, 0x05U, 0x00U, 0x57U, 0x00U})});
    fake.script.push_back({command_frame({0x1AU, 0x05U, 0x00U, 0x57U, 0x03U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1AU, 0x06U, 0x01U, 0x01U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x01U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x01U})});
}

// The restore transactions unkey() must issue for script_key's saved values.
void script_restore(FakeSerialLink& fake)
{
    fake.script.push_back({command_frame({0x1AU, 0x05U, 0x00U, 0x57U, 0x00U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1AU, 0x06U, 0x00U, 0x02U}), acknowledgment()});
}

TEST_CASE("configure validates and stays inert", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};

    auto bad = enabled_configuration();
    bad.baud = 4800U;
    REQUIRE(radio.configure(bad).code == StatusCode::invalid_configuration);

    REQUIRE(radio.configure(enabled_configuration()).is_ok());
    CHECK(radio.state() == RadioControlState::disconnected);
    CHECK(fake.opens == 0U);
    CHECK(fake.writes.empty());

    IcomCivConfiguration disabled{};
    REQUIRE(radio.configure(disabled).is_ok());
    CHECK(radio.state() == RadioControlState::disabled);
    CHECK(radio.set_frequency(7102000U).is_ok()); // disabled paths are no-ops
    CHECK(fake.opens == 0U);
    CHECK(fake.writes.empty());
}

TEST_CASE("tune writes exact BCD and requires a confirming readback", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());

    SECTION("confirmed readback succeeds with exact bytes on the wire")
    {
        fake.script.push_back({command_frame({0x05U, 0x00U, 0x20U, 0x10U, 0x07U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x03U}), reply_frame({0x03U, 0x00U, 0x20U, 0x10U, 0x07U, 0x00U})});
        REQUIRE(radio.set_frequency(7102000U).is_ok());
        CHECK_FALSE(fake.mismatched);
        CHECK(fake.opens == 1U);
        CHECK(fake.device_seen == "fake-civ");
        CHECK(fake.baud_seen == 19200U);
        CHECK(fake.writes.size() == 2U);
    }

    SECTION("a readback of a different frequency is refused")
    {
        fake.script.push_back({command_frame({0x05U, 0x00U, 0x20U, 0x10U, 0x07U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x03U}), reply_frame({0x03U, 0x00U, 0x50U, 0x45U, 0x14U, 0x00U})});
        REQUIRE(radio.set_frequency(7102000U).code == StatusCode::io_error);
    }

    SECTION("a missing confirmation reply times out and never claims a tuned radio")
    {
        fake.script.push_back({command_frame({0x05U, 0x00U, 0x20U, 0x10U, 0x07U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x03U}), {}}); // reply dropped
        REQUIRE(radio.set_frequency(7102000U).code == StatusCode::io_error);
    }

    SECTION("out-of-range frequencies are refused without touching the port")
    {
        REQUIRE(radio.set_frequency(144000000U).code == StatusCode::invalid_argument);
        CHECK(fake.writes.empty());
    }
}

TEST_CASE("a possibly transmitting radio refuses retune with no write", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());
    script_key(fake);
    REQUIRE(radio.key().is_ok());
    CHECK(radio.state() == RadioControlState::transmitting);

    const auto writes_before = fake.writes.size();
    CHECK(radio.set_frequency(7102000U).code == StatusCode::busy);
    CHECK(radio.set_tuner(true).code == StatusCode::busy);
    CHECK(radio.set_split(false).code == StatusCode::busy);
    CHECK(radio.select_vfo(false).code == StatusCode::busy);
    CHECK(radio.set_upper_sideband().code == StatusCode::busy);
    CHECK(radio.key().code == StatusCode::busy);
    CHECK(fake.writes.size() == writes_before); // refusals must not touch the wire
}

TEST_CASE("configure cannot replace authority or an opened link", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());
    script_key(fake);
    REQUIRE(radio.key().is_ok());

    // Keyed: neither a disable nor a rebind may replace the authority flags.
    IcomCivConfiguration disabled{};
    auto rebound = enabled_configuration();
    rebound.port.fill('\0');
    constexpr char other[] = "fake-civ-2";
    std::copy_n(other, sizeof(other), rebound.port.begin());
    CHECK(radio.configure(disabled).code == StatusCode::busy);
    CHECK(radio.configure(rebound).code == StatusCode::busy);
    CHECK(radio.state() == RadioControlState::transmitting); // state untouched

    // A failed unkey retains the pending restore; configure stays refused.
    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x01U})});
    REQUIRE(radio.unkey().code == StatusCode::io_error);
    CHECK(radio.configure(disabled).code == StatusCode::busy);

    // The same owner still releases the radio over the same transport.
    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
    script_restore(fake);
    REQUIRE(radio.unkey().is_ok());
    CHECK(radio.state() == RadioControlState::receive);

    // The link is open now: rebinding takes a fresh composition, not configure.
    CHECK(radio.configure(disabled).code == StatusCode::busy);
    CHECK(radio.configure(enabled_configuration()).code == StatusCode::busy);
}

TEST_CASE("a lost TX-OFF acknowledgment still confirms RX by readback", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());
    script_key(fake);
    REQUIRE(radio.key().is_ok());

    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), {}}); // TX OFF acknowledgment lost
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
    script_restore(fake); // proves the distinct saved values are written back
    REQUIRE(radio.unkey().is_ok());
    CHECK(radio.state() == RadioControlState::receive);
    CHECK_FALSE(fake.mismatched);
}

TEST_CASE("a failed OFF readback retains uncertainty until the same owner retries", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());
    script_key(fake);
    REQUIRE(radio.key().is_ok());

    // TX OFF acknowledged, but the radio still reads back TX: keep the worst case.
    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x01U})});
    REQUIRE(radio.unkey().code == StatusCode::io_error);
    CHECK(radio.state() == RadioControlState::unknown);
    CHECK(radio.set_frequency(7102000U).code == StatusCode::busy); // uncertainty retained

    // Same owner, same transport: the retry releases the radio and restores settings.
    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
    script_restore(fake); // proves the distinct saved values are written back
    REQUIRE(radio.unkey().is_ok());
    CHECK(radio.state() == RadioControlState::receive);
    CHECK_FALSE(fake.mismatched);
}

TEST_CASE("force_unkey releases a radio a fresh object never keyed", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());

    SECTION("unconditional TX OFF plus RX readback succeeds")
    {
        fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
        REQUIRE(radio.force_unkey().is_ok());
        CHECK(radio.state() == RadioControlState::receive);
        CHECK(fake.writes.size() == 2U); // plain unkey() would have short-circuited
    }

    SECTION("an unconfirmed RX readback assumes the worst and refuses to key")
    {
        fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x1CU, 0x00U}), {}}); // state query unanswered
        REQUIRE(radio.force_unkey().code == StatusCode::io_error);
        CHECK(radio.state() == RadioControlState::unknown);
        CHECK(radio.key().code == StatusCode::busy);
    }
}

TEST_CASE("the CI-V addresses come from the configuration", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};

    SECTION("another radio address is framed and answered")
    {
        auto configuration = enabled_configuration();
        configuration.radio_address = 0x94U; // an IC-7300's default
        REQUIRE(radio.configure(configuration).is_ok());
        fake.script.push_back({bytes_of({0xFEU, 0xFEU, 0x94U, 0xE0U, 0x1CU, 0x00U, 0x00U, 0xFDU}), bytes_of({0xFEU, 0xFEU, 0xE0U, 0x94U, 0xFBU, 0xFDU})});
        fake.script.push_back({bytes_of({0xFEU, 0xFEU, 0x94U, 0xE0U, 0x1CU, 0x00U, 0xFDU}), bytes_of({0xFEU, 0xFEU, 0xE0U, 0x94U, 0x1CU, 0x00U, 0x00U, 0xFDU})});
        REQUIRE(radio.force_unkey().is_ok());
        CHECK_FALSE(fake.mismatched);
    }

    SECTION("a reply from the default address is not this radio's")
    {
        auto configuration = enabled_configuration();
        configuration.radio_address = 0x94U;
        REQUIRE(radio.configure(configuration).is_ok());
        fake.script.push_back({{}, acknowledgment()});
        fake.script.push_back({{}, reply_frame({0x1CU, 0x00U, 0x00U})});
        CHECK(radio.force_unkey().code == StatusCode::timeout); // TX OFF never acknowledged by this radio
        CHECK(radio.state() == RadioControlState::unknown);
    }

    SECTION("frame bytes and equal addresses are refused")
    {
        auto configuration = enabled_configuration();
        configuration.radio_address = 0xFEU;
        CHECK(radio.configure(configuration).code == StatusCode::invalid_configuration);
        configuration.radio_address = 0xE0U;
        CHECK(radio.configure(configuration).code == StatusCode::invalid_configuration);
    }
}

TEST_CASE("the tuner switches in and out of line only on a confirming readback", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());

    SECTION("in line, confirmed")
    {
        fake.script.push_back({command_frame({0x1CU, 0x01U, 0x01U}), acknowledgment()});
        fake.script.push_back({command_frame({0x1CU, 0x01U}), reply_frame({0x1CU, 0x01U, 0x01U})});
        REQUIRE(radio.set_tuner(true).is_ok());
        CHECK_FALSE(fake.mismatched);
    }

    SECTION("out of line, but the radio reads back in line")
    {
        fake.script.push_back({command_frame({0x1CU, 0x01U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x1CU, 0x01U}), reply_frame({0x1CU, 0x01U, 0x01U})});
        REQUIRE(radio.set_tuner(false).code == StatusCode::io_error);
    }

    SECTION("no start-tuning value is ever sent")
    {
        fake.script.push_back({command_frame({0x1CU, 0x01U, 0x01U}), acknowledgment()});
        fake.script.push_back({command_frame({0x1CU, 0x01U}), reply_frame({0x1CU, 0x01U, 0x01U})});
        REQUIRE(radio.set_tuner(true).is_ok());
        for (const auto& write : fake.writes)
        {
            const bool start_tuning = write.size() >= 7U && write[4] == std::byte{0x1C} && write[5] == std::byte{0x01} && write[6] == std::byte{0x02};
            CHECK_FALSE(start_tuning);
        }
    }
}

TEST_CASE("split is set and read back; VFO select is acknowledged only", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());

    SECTION("split on, confirmed")
    {
        fake.script.push_back({command_frame({0x0FU, 0x01U}), acknowledgment()});
        fake.script.push_back({command_frame({0x0FU}), reply_frame({0x0FU, 0x01U})});
        REQUIRE(radio.set_split(true).is_ok());
        CHECK_FALSE(fake.mismatched);
    }

    SECTION("split off, but a duplex offset reads back")
    {
        fake.script.push_back({command_frame({0x0FU, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x0FU}), reply_frame({0x0FU, 0x11U})});
        REQUIRE(radio.set_split(false).code == StatusCode::io_error);
    }

    SECTION("VFO B on its acknowledgment")
    {
        fake.script.push_back({command_frame({0x07U, 0x01U}), acknowledgment()});
        REQUIRE(radio.select_vfo(true).is_ok());
        CHECK_FALSE(fake.mismatched);
        CHECK_FALSE(radio.capabilities().vfo_readback);
    }
}

TEST_CASE("a reply timeout is the protocol's own deadline, on the injected clock", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());

    fake.script.push_back({command_frame({0x1CU, 0x00U}), {}}); // never answered
    REQUIRE(radio.confirm_idle_receive().code == StatusCode::unavailable);
    CHECK(clock.slept >= 300U);
    CHECK(clock.slept < 310U);
}

TEST_CASE("key settles on the injected clock, and a caller can skip it", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());

    script_key(fake);
    REQUIRE(radio.key(std::chrono::milliseconds{0}).is_ok());
    CHECK(clock.slept == 0U);
    CHECK(radio.state() == RadioControlState::transmitting);

    // The software TX limit runs on the same clock.
    CHECK_FALSE(radio.transmit_expired());
    CHECK(radio.key(std::chrono::milliseconds{0}).code == StatusCode::busy);
    clock.now += 300000U;
    CHECK(radio.transmit_expired());
}

TEST_CASE("key rejects invalid settle durations before any radio operation", "[icom-civ]")
{
    for (const auto settle : {std::chrono::milliseconds{-1}, std::chrono::milliseconds::min(),
                              std::chrono::milliseconds{300000}, std::chrono::milliseconds{4294967296LL},
                              std::chrono::milliseconds::max()})
    {
        FakeSerialLink fake{};
        FakeClock clock{};
        IcomCiv radio{fake, clock};
        REQUIRE(radio.configure(enabled_configuration()).is_ok());

        CHECK(radio.key(settle).code == StatusCode::invalid_argument);
        CHECK(fake.opens == 0U);
        CHECK(fake.writes.empty());
        CHECK(clock.slept == 0U);
        CHECK(radio.state() == RadioControlState::disconnected);
    }
}

TEST_CASE("key settling uses the remaining transmit budget across clock wrap", "[icom-civ]")
{
    for (const auto settle_ms : {299949, 299950})
    {
        FakeSerialLink fake{};
        FakeClock clock{};
        clock.now = 0xFFFFFFF0U;
        fake.clock = &clock;
        IcomCiv radio{fake, clock};
        REQUIRE(radio.configure(enabled_configuration()).is_ok());
        script_key(fake);
        fake.script.back().elapsed_ms = 50U; // Time spent obtaining TX confirmation.
        fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
        fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
        script_restore(fake);

        const auto keyed = radio.key(std::chrono::milliseconds{settle_ms});
        if (settle_ms == 299949)
        {
            REQUIRE(keyed.is_ok());
            CHECK(clock.slept == 299949U);
            CHECK_FALSE(radio.transmit_expired());
            ++clock.now;
            CHECK(radio.transmit_expired());
            REQUIRE(radio.unkey().is_ok());
        }
        else
        {
            CHECK(keyed.code == StatusCode::timeout);
            CHECK(clock.slept == 0U);
            CHECK(radio.state() == RadioControlState::fault);
            CHECK_FALSE(radio.transmit_expired());
        }
        CHECK(fake.next == fake.script.size());
        CHECK_FALSE(fake.mismatched);
    }
}

TEST_CASE("key releases transmit if its settle wait wakes after the limit", "[icom-civ]")
{
    FakeSerialLink fake{};
    FakeClock clock{};
    IcomCiv radio{fake, clock};
    REQUIRE(radio.configure(enabled_configuration()).is_ok());
    script_key(fake);
    fake.script.push_back({command_frame({0x1CU, 0x00U, 0x00U}), acknowledgment()});
    fake.script.push_back({command_frame({0x1CU, 0x00U}), reply_frame({0x1CU, 0x00U, 0x00U})});
    script_restore(fake);
    clock.late_wake_ms = 300000U;

    CHECK(radio.key(std::chrono::milliseconds{100}).code == StatusCode::timeout);
    CHECK(radio.state() == RadioControlState::fault);
    CHECK_FALSE(radio.transmit_expired());
    CHECK(fake.next == fake.script.size());
    CHECK_FALSE(fake.mismatched);
}

} // namespace
