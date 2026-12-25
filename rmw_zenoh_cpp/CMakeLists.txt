cmake_minimum_required(VERSION 3.20)
project(rmw_zenoh_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# ament_cmake_ros_core provides the ament_ros_defaults target which sets the
# default C++ (C++20) and C (C17) standards for ROS packages.
find_package(ament_cmake_ros_core REQUIRED)

find_package(ament_index_cpp REQUIRED)
find_package(fastcdr CONFIG REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rcutils REQUIRED)
find_package(rosidl_buffer_backend_registry REQUIRED)
find_package(rosidl_typesupport_fastrtps_c REQUIRED)
find_package(rosidl_typesupport_fastrtps_cpp REQUIRED)
find_package(rmw REQUIRED)
find_package(rmw_test_fixture REQUIRED)
find_package(tracetools REQUIRED)
find_package(zenoh_cpp_vendor REQUIRED)

add_library(rmw_zenoh_cpp SHARED
  src/detail/buffer_backend_loader.cpp
  src/detail/attachment_helpers.cpp
  src/detail/cdr.cpp
  src/detail/event.cpp
  src/detail/identifier.cpp
  src/detail/graph_cache.cpp
  src/detail/guard_condition.cpp
  src/detail/liveliness_utils.cpp
  src/detail/logging.cpp
  src/detail/message_type_support.cpp
  src/detail/qos.cpp
  src/detail/rmw_client_data.cpp
  src/detail/rmw_context_impl_s.cpp
  src/detail/rmw_publisher_data.cpp
  src/detail/rmw_node_data.cpp
  src/detail/rmw_service_data.cpp
  src/detail/rmw_subscription_data.cpp
  src/detail/service_type_support.cpp
  src/detail/simplified_xxhash3.cpp
  src/detail/type_support.cpp
  src/detail/type_support_common.cpp
  src/detail/zenoh_config.cpp
  src/detail/zenoh_utils.cpp
  src/rmw_event.cpp
  src/rmw_get_network_flow_endpoints.cpp
  src/rmw_get_node_info_and_types.cpp
  src/rmw_get_service_endpoint_info.cpp
  src/rmw_get_service_names_and_types.cpp
  src/rmw_get_topic_endpoint_info.cpp
  src/rmw_get_topic_names_and_types.cpp
  src/rmw_init_options.cpp
  src/rmw_init.cpp
  src/rmw_qos.cpp
  src/rmw_zenoh.cpp
)

target_link_libraries(rmw_zenoh_cpp
  PRIVATE
    ament_index_cpp::ament_index_cpp
    fastcdr
    rcpputils::rcpputils
    rcutils::rcutils
    rosidl_buffer_backend_registry::rosidl_buffer_backend_registry
    rosidl_typesupport_fastrtps_c::rosidl_typesupport_fastrtps_c
    rosidl_typesupport_fastrtps_cpp::rosidl_typesupport_fastrtps_cpp
    rmw::rmw
    tracetools::tracetools
    zenohcxx::zenohc
  PUBLIC
    ament_cmake_ros_core::ament_ros_defaults
)

configure_rmw_library(rmw_zenoh_cpp)

target_include_directories(rmw_zenoh_cpp
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_include_directories(rmw_zenoh_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_definitions(rmw_zenoh_cpp
  PRIVATE
    RMW_VERSION_MAJOR=${rmw_VERSION_MAJOR}
    RMW_VERSION_MINOR=${rmw_VERSION_MINOR}
    RMW_VERSION_PATCH=${rmw_VERSION_PATCH}
)

add_library(rmw_zenoh_cpp_test_fixture SHARED
  src/detail/logging.cpp
  src/detail/zenoh_config.cpp
  src/rmw_test_fixture.cpp
)

target_compile_definitions(rmw_zenoh_cpp_test_fixture PRIVATE
  RMW_TEST_FIXTURE_BUILDING_DLL
)

target_link_libraries(rmw_zenoh_cpp_test_fixture
  PRIVATE
    ament_index_cpp::ament_index_cpp
    nlohmann_json::nlohmann_json
    rcpputils::rcpputils
    rmw_test_fixture::rmw_test_fixture
    zenohcxx::zenohc
  PUBLIC
    ament_cmake_ros_core::ament_ros_defaults
)

ament_export_targets(export_rmw_zenoh_cpp)
ament_export_dependencies(ament_cmake_ros_core)

register_rmw_implementation(
  "c:rosidl_typesupport_fastrtps_c:rosidl_typesupport_introspection_c"
  "cpp:rosidl_typesupport_fastrtps_cpp:rosidl_typesupport_introspection_cpp")

if(BUILD_TESTING)
  find_package(ament_cmake_copyright REQUIRED)
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_copyright(EXCLUDE src/detail/simplified_xxhash3.cpp src/detail/simplified_xxhash3.hpp)
  ament_cpplint()
  ament_lint_cmake()
  ament_uncrustify()
  ament_xmllint()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_endpoint_info test/test_endpoint_info.cpp)
  target_include_directories(test_endpoint_info PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(test_endpoint_info
    rmw::rmw
    rosidl_runtime_c::rosidl_runtime_c
    zenohcxx::zenohc
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_gtest(test_liveliness_utils
    test/test_liveliness_utils.cpp
    src/detail/liveliness_utils.cpp
    src/detail/logging.cpp
    src/detail/qos.cpp
    src/detail/simplified_xxhash3.cpp
  )
  target_include_directories(test_liveliness_utils PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(test_liveliness_utils
    rcpputils::rcpputils
    rcutils::rcutils
    rmw::rmw
    zenohcxx::zenohc
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_gtest(test_graph_cache
    test/test_graph_cache.cpp
    src/detail/graph_cache.cpp
    src/detail/liveliness_utils.cpp
    src/detail/logging.cpp
    src/detail/qos.cpp
    src/detail/simplified_xxhash3.cpp
    src/rmw_qos.cpp
  )
  target_include_directories(test_graph_cache PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(test_graph_cache
    rcpputils::rcpputils
    rcutils::rcutils
    rmw::rmw
    rosidl_runtime_c::rosidl_runtime_c
    zenohcxx::zenohc
    ament_cmake_ros_core::ament_ros_defaults
  )
endif()

install(
  TARGETS rmw_zenoh_cpp rmw_zenoh_cpp_test_fixture
  EXPORT export_rmw_zenoh_cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

add_executable(rmw_zenohd
  src/detail/liveliness_utils.cpp
  src/detail/logging.cpp
  src/detail/qos.cpp
  src/detail/simplified_xxhash3.cpp
  src/detail/zenoh_config.cpp
  src/zenohd/main.cpp
)

target_link_libraries(rmw_zenohd
  PRIVATE
    ament_index_cpp::ament_index_cpp
    rcutils::rcutils
    rcpputils::rcpputils
    rmw::rmw
    zenohcxx::zenohc
    ament_cmake_ros_core::ament_ros_defaults
)

install(
  TARGETS rmw_zenohd
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
