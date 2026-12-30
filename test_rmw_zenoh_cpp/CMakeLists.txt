cmake_minimum_required(VERSION 3.20)
project(test_rmw_zenoh_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # ament_cmake_ros_core provides the ament_ros_defaults target which sets the
  # default C++ (C++20) and C (C17) standards for ROS packages.
  find_package(ament_cmake_ros_core REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_lint_common REQUIRED)
  find_package(rcl REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rcpputils REQUIRED)
  find_package(rmw_zenoh_cpp REQUIRED)
  find_package(rosidl_typesupport_fastrtps_cpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(test_msgs REQUIRED)
  find_package(zenoh_cpp_vendor REQUIRED)

  ament_lint_auto_find_test_dependencies()

  ament_add_ros_isolated_gtest(test_rmw_zenoh_session
    test/test_rmw_zenoh_session.cpp
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_rmw_zenoh_session
    rcl::rcl
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    zenohcxx::zenohc
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_client_destroy_during_reply
    test/test_client_destroy_during_reply.cpp
    TIMEOUT 120
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_client_destroy_during_reply
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    rcpputils::rcpputils
    ${test_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_service_destroy_during_request
    test/test_service_destroy_during_request.cpp
    TIMEOUT 120
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_service_destroy_during_request
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    rcpputils::rcpputils
    ${test_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_subscription_destroy_during_sample
    test/test_subscription_destroy_during_sample.cpp
    TIMEOUT 120
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_subscription_destroy_during_sample
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    rcpputils::rcpputils
    ${test_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_publish_during_shutdown
    test/test_publish_during_shutdown.cpp
    TIMEOUT 120
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_publish_during_shutdown
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    rcpputils::rcpputils
    ${test_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_deserialize_out_of_bounds
    test/test_deserialize_out_of_bounds.cpp
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_deserialize_out_of_bounds
    rclcpp::rclcpp
    ${test_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_rmw_zenoh_sequence_number
    test/test_rmw_zenoh_sequence_number.cpp
    ../rmw_zenoh_cpp/src/detail/liveliness_utils.cpp
    ../rmw_zenoh_cpp/src/detail/logging.cpp
    ../rmw_zenoh_cpp/src/detail/qos.cpp
    ../rmw_zenoh_cpp/src/detail/simplified_xxhash3.cpp
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_include_directories(test_rmw_zenoh_sequence_number PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../rmw_zenoh_cpp/src")
  target_link_libraries(test_rmw_zenoh_sequence_number
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    zenohcxx::zenohc
    rcpputils::rcpputils
    rosidl_typesupport_fastrtps_cpp::rosidl_typesupport_fastrtps_cpp
    ${std_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )

  ament_add_ros_isolated_gtest(test_matched_count_during_graph_change
    test/test_matched_count_during_graph_change.cpp
    TIMEOUT 120
    ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp)
  target_link_libraries(test_matched_count_during_graph_change
    rclcpp::rclcpp
    rmw_zenoh_cpp::rmw_zenoh_cpp
    ${test_msgs_TARGETS}
    ament_cmake_ros_core::ament_ros_defaults
  )
endif()

ament_package()
