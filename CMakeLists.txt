cmake_minimum_required(VERSION 3.12)
project(delto_tcp_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)

# Create library
add_library(${PROJECT_NAME} SHARED
  src/delto_developer_TCP.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Export targets
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

# Install headers
install(
  DIRECTORY include/
  DESTINATION include
)

# Install library
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_position_resolution tests/position_resolution.cpp)
  target_link_libraries(test_position_resolution ${PROJECT_NAME})
  add_test(NAME position_resolution COMMAND test_position_resolution)
  find_package(Threads REQUIRED)
  add_executable(test_fingertip_layouts tests/fingertip_layouts.cpp)
  target_link_libraries(test_fingertip_layouts ${PROJECT_NAME} Threads::Threads)
  add_test(NAME fingertip_layouts COMMAND test_fingertip_layouts)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(read_only_probe tests/read_only_probe.cpp)
  target_link_libraries(read_only_probe ${PROJECT_NAME})
  add_test(NAME version_framing COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/version_frame.py $<TARGET_FILE:read_only_probe>)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
