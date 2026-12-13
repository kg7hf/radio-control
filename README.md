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

## Run the host tests

Use CMake 3.22 or newer and a C++23 compiler. From the RadioControl repository
root, these commands work in a POSIX shell or PowerShell. They fetch the public
Catch2 source used for the release checks into a sibling directory, then build
and run the Icom, Yaesu and channel-control tests in a separate build directory:

```sh
git clone https://github.com/catchorg/Catch2.git ../Catch2
git -C ../Catch2 checkout --detach 317ac1ed4c0bb6e6b91eafc817e05c488feffcb3
cmake -S . -B build-tests -DCMAKE_BUILD_TYPE=Release -DRADIO_CONTROL_BUILD_TESTS=ON -DCMAKE_DISABLE_FIND_PACKAGE_Catch2=ON "-DRADIO_CONTROL_CATCH2_SOURCE_DIR=$PWD/../Catch2"
cmake --build build-tests --config Release --parallel 2
ctest --test-dir build-tests -C Release --output-on-failure --no-tests=error --parallel 2
```

The Catch2 revision above is v3.16.0. The find-package switch makes this recipe
use that source even if another Catch2 package is installed. To use an installed
Catch2 3 package instead, use a fresh build directory, omit both Catch2-specific
`-D` arguments and, if needed, set `CMAKE_PREFIX_PATH` to its installation prefix. No modem-core or other modem
repository is required. Catch2 retains its own license and is not installed
with RadioControl. Tests use simulated serial links and clocks; they do not open
a device or qualify radio, PTT or relay behavior.

## Use the installed library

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
