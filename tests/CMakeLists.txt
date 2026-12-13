# Host unit tests: each protocol against a fake serial link and a fake clock.
# No device opens. Catch2 3: an installed package, else the source tree named
# by RADIO_CONTROL_CATCH2_SOURCE_DIR.

find_package(Catch2 3 QUIET)

if(NOT Catch2_FOUND)
    if(RADIO_CONTROL_CATCH2_SOURCE_DIR STREQUAL "")
        message(FATAL_ERROR "The tests need Catch2 3: install it, set RADIO_CONTROL_CATCH2_SOURCE_DIR to a Catch2 source tree, or set RADIO_CONTROL_BUILD_TESTS=OFF")
    endif()
    add_subdirectory("${RADIO_CONTROL_CATCH2_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/catch2" EXCLUDE_FROM_ALL)
    list(APPEND CMAKE_MODULE_PATH ${RADIO_CONTROL_CATCH2_SOURCE_DIR}/extras)
endif()

include(Catch)

add_executable(radio_control_icom_civ_tests icom_civ_tests.cpp)
target_link_libraries(radio_control_icom_civ_tests PRIVATE RadioControl::RadioControl Catch2::Catch2WithMain)

# The station's scan and key steps over IcomCiv and a simulated IC-9100.
add_executable(radio_control_channel_control_tests channel_control_tests.cpp)
target_link_libraries(radio_control_channel_control_tests PRIVATE RadioControl::RadioControl Catch2::Catch2WithMain)

# The Yaesu FT-817 CAT protocol over a simulated FT-817, and the station's steps over it.
add_executable(radio_control_yaesu_ft817_tests yaesu_ft817_tests.cpp)
target_link_libraries(radio_control_yaesu_ft817_tests PRIVATE RadioControl::RadioControl Catch2::Catch2WithMain)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(radio_control_yaesu_ft817_tests PRIVATE -Wall -Wextra -Werror)
    target_compile_options(radio_control_icom_civ_tests PRIVATE -Wall -Wextra -Werror)
    target_compile_options(radio_control_channel_control_tests PRIVATE -Wall -Wextra -Werror)
endif()

catch_discover_tests(radio_control_icom_civ_tests TEST_PREFIX "icom_civ: ")
catch_discover_tests(radio_control_channel_control_tests TEST_PREFIX "channel_control: ")
catch_discover_tests(radio_control_yaesu_ft817_tests TEST_PREFIX "yaesu_ft817: ")
