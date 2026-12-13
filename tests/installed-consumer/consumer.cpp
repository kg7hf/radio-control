// SPDX-License-Identifier: GPL-3.0-or-later
#include <radio_control/icom/icom_civ.hpp>
#include <radio_control/yaesu/yaesu_ft817.hpp>

class Clock final : public radio_control::Clock {
public:
    std::uint32_t now_ms() const noexcept override { return 0U; }
    void sleep_ms(std::uint32_t) noexcept override {}
};
class Link final : public radio_control::SerialLink {
public:
    radio_control::Status open(const char*, std::uint32_t) noexcept override { return {}; }
    bool is_open() const noexcept override { return false; }
    radio_control::Result<std::size_t> read_available(std::span<std::byte>) noexcept override { return 0U; }
    radio_control::Status write_all(std::span<const std::byte>) noexcept override { return {}; }
    radio_control::Status close_checked() noexcept override { return {}; }
};
int main() {
    Clock clock;
    Link link;
    radio_control::IcomCiv icom{link, clock};
    radio_control::YaesuFt817 yaesu{link, clock};
    // Constructors, virtual functions and destructors must resolve from the installed archive.
    (void)icom.capabilities();
    (void)yaesu.capabilities();
    return 0;
}
