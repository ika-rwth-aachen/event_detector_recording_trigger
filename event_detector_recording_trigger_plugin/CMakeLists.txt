cmake_minimum_required(VERSION 3.8)
project(event_detector_recording_trigger_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(event_detector REQUIRED)
find_package(event_detector_bag_recording_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_msgs_utils REQUIRED)
find_package(shadow_mode_detection_eval_msgs REQUIRED)
find_package(Boost REQUIRED)

set(TARGET_NAME event_detector_recording_trigger_plugin)

add_library(${TARGET_NAME} SHARED
  src/rules/bag_recording_proximity/BagRecordingProximityRule.cpp
  src/rules/lidar_object_detection/LidarObjectDetectionRule.cpp
  src/rules/lidar_object_detection/box_utils.cpp
  src/rules/shadow_mode_evaluator/ShadowModeEvaluatorRule.cpp
  src/rules/shadow_mode_evaluator/discrepancy.cpp
  src/rules/shadow_mode_evaluator/temporal.cpp
  src/BagRecordingTriggerRule.cpp
)

pluginlib_export_plugin_description_file(event_detector plugins.xml)

target_include_directories(${TARGET_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${TARGET_NAME} PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(${TARGET_NAME}
  event_detector
  event_detector_bag_recording_msgs
  pluginlib
  rclcpp
  perception_msgs
  perception_msgs_utils
  shadow_mode_detection_eval_msgs
  Boost
)

install(TARGETS ${TARGET_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/format/.clang-format)
  set(ament_cmake_clang_tidy_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/.clang-tidy)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/ament_flake8.ini)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_shadow_mode_core test/test_shadow_mode_core.cpp)
  target_link_libraries(test_shadow_mode_core ${TARGET_NAME})
endif()

ament_package()
