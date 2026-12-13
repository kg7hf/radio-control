# RadioControl

Portable C++23 radio control for the Icom IC-9100 and Yaesu FT-817/FT-817ND.
The application supplies the serial transport and monotonic clock. The library
does not open a PC serial port, run a USB stack, generate modem audio or depend
on a UI, RTOS or modem library.

Licensed under GPL-3.0-or-later; see COPYING. This is a source package.
A successful host test does not qualify a connected radio or its relay behavior.

## Build and install

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DRADIO_CONTROL_BUILD_TESTS=OFF -DCMAKE_INSTALL_PREFIX=/path/to/prefix
cmake --build build --config Release
cmake --install build --config Release
```

To run host tests, set RADIO_CONTROL_BUILD_TESTS=ON and supply either an
installed Catch2 3 package or RADIO_CONTROL_CATCH2_SOURCE_DIR pointing to a
Catch2 3 source checkout. Catch2 retains its own license and is not installed
with RadioControl. Tests use simulated serial links; they do not access hardware.

Consumers use:

```cmake
find_package(RadioControl 0.1 CONFIG REQUIRED)
target_link_libraries(application PRIVATE RadioControl::RadioControl)
```

The source-tree target has the same name. Headers are included as
`<radio_control/radio.hpp>`. The static library is position independent for
shared-library consumers. Build the package with the same compiler, architecture
and C++ runtime as its consumer. No cross-toolchain binary compatibility is promised.

## Integration

[The integration guide](docs/public/integration.md) describes ownership,
configuration, deadlines and error handling. Public headers document individual
methods and their preconditions. [The installed consumer](tests/installed-consumer/consumer.cpp)
is a hardware-free link example, not an operational radio application.
