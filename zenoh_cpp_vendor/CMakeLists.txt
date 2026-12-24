cmake_minimum_required(VERSION 3.16)
project(zenoh_cpp_vendor)

# Note: this package has no compiled targets of its own; it only drives the
# vendored zenoh-c / zenoh-cpp external projects, which set their own C++
# standard. There is therefore no local target to apply a C++ standard to.

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_vendor_package REQUIRED)

option(USE_SYSTEM_ZENOH "Use non-vendored zenoh from the system" OFF)

if(USE_SYSTEM_ZENOH)
  find_package(zenohc REQUIRED)
  find_package(zenohcxx REQUIRED)
  message(STATUS "Using system zenohc version: ${zenohc_VERSION}")
  message(STATUS "Using system zenohcxx version: ${zenohcxx_VERSION}")
else()
  # Add a set of usefull features that are not enabled by default in zenoh-c.
  # For a complete list of features see: https://github.com/eclipse-zenoh/zenoh/blob/main/zenoh/Cargo.toml
  # Note: the list of features are separated with whitespaces.
  # However, if you want to add other cargo build flags, use "$<SEMICOLON>" as separator and not ";" as the
  # latter is a list separater in cmake and hence the string will be split into two when expanded.
  set(ZENOHC_EXTRA_FEATURES "" CACHE STRING "Additional zenoh-c cargo features, space separated (e.g. stats)")
  set(ZENOHC_CARGO_FLAGS "--features=shared-memory zenoh/transport_serial ${ZENOHC_EXTRA_FEATURES}")

  include(get_cargo_version.cmake)
  get_cargo_version()

  # zenoh version:     https://github.com/eclipse-zenoh/zenoh/commit/cc839802639e3b7ebea50990f7a819fe8990b0fe
  # zenoh-c version:   https://github.com/eclipse-zenoh/zenoh-c/commit/363554eef1a52b1c59a37fc2c8aa87ec1aa8e52e
  # zenoh-cpp version: https://github.com/eclipse-zenoh/zenoh-cpp/commit/20eb0bef670e150d3750ca0739dcb28cd7909e2e
  # zenoh 1.10.2
  set(zenoh_c_commit 363554eef1a52b1c59a37fc2c8aa87ec1aa8e52e)
  set(zenoh_cpp_commit 20eb0bef670e150d3750ca0739dcb28cd7909e2e)

  ament_vendor(zenoh_c_vendor
    VCS_URL https://github.com/eclipse-zenoh/zenoh-c.git
    VCS_VERSION ${zenoh_c_commit}
    CMAKE_ARGS
      "-DZENOHC_CARGO_FLAGS=${ZENOHC_CARGO_FLAGS}"
      "-DZENOHC_BUILD_WITH_UNSTABLE_API=TRUE"
      "-DZENOHC_CUSTOM_TARGET=${ZENOHC_CUSTOM_TARGET}"
  )

  ament_vendor(zenoh_cpp_vendor
    VCS_URL https://github.com/eclipse-zenoh/zenoh-cpp
    VCS_VERSION ${zenoh_cpp_commit}
    CMAKE_ARGS
      -DZENOHCXX_ZENOHC=OFF
  )

  externalproject_add_stepdependencies(zenoh_cpp_vendor configure zenoh_c_vendor)
endif()

ament_export_dependencies(zenohc)
ament_export_dependencies(zenohcxx)

ament_package()
