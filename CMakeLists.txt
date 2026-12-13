cmake_minimum_required(VERSION 3.22)

# Radio control shared by the modem firmware and modem-terminal: a
# brand-neutral radio interface (include/radio_control/radio.hpp) and the
# per-brand protocols that implement it (Icom CI-V first).
#
# Portable C++23 with no heap, no exceptions thrown and no OS calls: the
# application supplies the serial link and the clock. The same sources build
# into a PC application and into the modem's Cortex-M4 image.
#
# Consumers either install this and find_package(RadioControl), or
# add_subdirectory() it (the firmware, as a submodule). Either way they link
# RadioControl::RadioControl.

project(RadioControl VERSION 0.1.0 LANGUAGES CXX)
include(GNUInstallDirs)

option(RADIO_CONTROL_BUILD_TESTS "Build the host unit tests (needs Catch2 3)" ${PROJECT_IS_TOP_LEVEL})
set(RADIO_CONTROL_CATCH2_SOURCE_DIR "" CACHE PATH "A Catch2 3 source tree to build the tests with, when no installed Catch2 is found")

add_library(radio_control STATIC
    src/channel_control.cpp
    src/icom/icom_civ.cpp
    src/yaesu/yaesu_ft817.cpp)
add_library(RadioControl::RadioControl ALIAS radio_control)
# The installed package exports this name, so a consumer links the same RadioControl::RadioControl
# whether it add_subdirectory()s the library or find_package()s it.
set_target_properties(radio_control PROPERTIES EXPORT_NAME RadioControl)
# Consumers link it into shared objects (modem-terminal's provider modules), and a static
# library that is not position independent cannot go into one on Linux.
set_target_properties(radio_control PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_compile_features(radio_control PUBLIC cxx_std_23)
target_include_directories(radio_control PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

if(PROJECT_IS_TOP_LEVEL AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(radio_control PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Werror)
endif()

#-----------------------------------------------------------
# Install: headers, the library and a RadioControl package.
#-----------------------------------------------------------
include(CMakePackageConfigHelpers)

install(TARGETS radio_control EXPORT RadioControlTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT RadioControlTargets
    NAMESPACE RadioControl::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/RadioControl)

configure_package_config_file(cmake/RadioControlConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/RadioControlConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/RadioControl)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/RadioControlConfigVersion.cmake
    COMPATIBILITY SameMinorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/RadioControlConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/RadioControlConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/RadioControl)

if(RADIO_CONTROL_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

install(FILES COPYING DESTINATION ${CMAKE_INSTALL_DATADIR}/licenses/RadioControl)
