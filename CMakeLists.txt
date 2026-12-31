cmake_minimum_required(VERSION 3.16)
project(xsens_mtw_client VERSION 0.0.1 LANGUAGES CXX)

# Options:
#   XSENS_SDK_DIR       ""   folder of the library of Xsens, when it is not in /usr/local/xsens
#   WITH_XDA            ON   OFF: without the library of Xsens. All is built, but it never finds
#                            a station: only for checks on a computer without that library
#   WITH_EXAMPLES       ON   the program xsens_mtw_monitor
#   WITH_TESTS          OFF  the unit tests for ctest, and the programs feature_test and
#                            performance_test, which need a station (gtest)
#   ENABLE_SANITIZER    ""   address or thread
#   BUILD_SHARED_LIBS   OFF  a shared library instead of a static one

option(WITH_XDA "Build with the library of Xsens" ON)
option(WITH_EXAMPLES "Build xsens_mtw_monitor" ON)
option(WITH_TESTS "Build the tests" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)  # a ROS component is a shared library
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(cmake/compiler_options.cmake)
include(cmake/sanitizers.cmake)
if(WITH_XDA)
    include(cmake/xsens_library.cmake)
endif()

find_package(Threads REQUIRED)

# --- the library ---

# The orientation filters, copied without a change: compiled without our warnings and checks.
add_library(xsens_mtw_client_filters OBJECT
    third_party/imu_tools/complementary_filter.cpp
    third_party/vqf/vqf.cpp
)
target_include_directories(xsens_mtw_client_filters PRIVATE third_party/imu_tools)
target_enable_sanitizer(xsens_mtw_client_filters)

add_library(xsens_mtw_client
    src/client/client.cpp
    src/client/critical.cpp
    src/client/types.cpp
    $<IF:$<BOOL:${WITH_XDA}>,src/connection/station.cpp,src/connection/station_without_xda.cpp>
    src/filters/complementary_filter.cpp
    src/filters/orientation_filter.cpp
    src/filters/vqf_filter.cpp
    src/sensors/inertial_sensor.cpp
    src/sensors/sensor.cpp
    src/timing/rate_meter.cpp
    src/timing/sample_clock.cpp
    src/timing/sample_grouper.cpp
    src/timing/station_clock.cpp
    $<TARGET_OBJECTS:xsens_mtw_client_filters>
)
add_library(xsens_mtw_client::xsens_mtw_client ALIAS xsens_mtw_client)
target_include_directories(xsens_mtw_client
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        src
)
target_include_directories(xsens_mtw_client SYSTEM PRIVATE
    third_party/imu_tools
    third_party/vqf
)
target_compile_features(xsens_mtw_client PUBLIC cxx_std_17)
target_link_libraries(xsens_mtw_client PRIVATE Threads::Threads)
if(WITH_XDA)
    target_include_directories(xsens_mtw_client SYSTEM PRIVATE ${XSENS_INCLUDE_DIR})
    target_link_libraries(xsens_mtw_client
        PRIVATE ${XSENS_DEVICE_LIBRARY} ${XSENS_TYPES_LIBRARY}
    )
    # Whoever links this library finds the one of Xsens also when it runs.
    target_link_options(xsens_mtw_client PUBLIC "LINKER:-rpath,${XSENS_LIBRARY_DIR}")
endif()
target_apply_compiler_options(xsens_mtw_client)
target_enable_sanitizer(xsens_mtw_client)

# --- the example ---

if(WITH_EXAMPLES)
    add_executable(xsens_mtw_monitor examples/xsens_mtw_monitor.cpp)
    target_link_libraries(xsens_mtw_monitor PRIVATE xsens_mtw_client Threads::Threads)
    target_apply_compiler_options(xsens_mtw_monitor)
    target_enable_sanitizer(xsens_mtw_monitor)
    install(TARGETS xsens_mtw_monitor RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# --- the tests ---

if(WITH_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)
    include(GoogleTest)
    add_executable(unit_test
        tests/unit/client_test.cpp
        tests/unit/rate_meter_test.cpp
        tests/unit/sample_clock_test.cpp
        tests/unit/sample_grouper_test.cpp
        tests/unit/sensor_test.cpp
        tests/unit/settings_test.cpp
        tests/unit/station_clock_test.cpp
    )
    target_include_directories(unit_test PRIVATE src)
    target_link_libraries(unit_test PRIVATE xsens_mtw_client GTest::gtest_main)
    gtest_discover_tests(unit_test)

    # With hardware. ctest does not know these two: a person starts them.
    add_executable(feature_test tests/hardware/feature_test.cpp)
    add_executable(performance_test tests/hardware/performance_test.cpp)
    target_link_libraries(feature_test PRIVATE xsens_mtw_client GTest::gtest Threads::Threads)
    target_link_libraries(performance_test PRIVATE xsens_mtw_client GTest::gtest Threads::Threads)

    foreach(test unit_test feature_test performance_test)
        target_apply_compiler_options(${test})
        target_enable_sanitizer(${test})
    endforeach()
endif()

# --- install: other packages use find_package(xsens_mtw_client) ---

install(TARGETS xsens_mtw_client EXPORT xsens_mtw_clientTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/xsens_mtw_client DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT xsens_mtw_clientTargets
    NAMESPACE xsens_mtw_client::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/xsens_mtw_client
)
configure_package_config_file(
    cmake/xsens_mtw_clientConfig.cmake.in xsens_mtw_clientConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/xsens_mtw_client
)
write_basic_package_version_file(xsens_mtw_clientConfigVersion.cmake COMPATIBILITY SameMajorVersion)
install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/xsens_mtw_clientConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/xsens_mtw_clientConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/xsens_mtw_client
)
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/xsens_mtw_client)
