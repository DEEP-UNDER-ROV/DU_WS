cmake_minimum_required(VERSION 3.8)
project(rov_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(rov_sim_training)
find_package(gz-sim8 REQUIRED)
find_package(RapidJSON REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(ArduPilotPlugin SHARED
  plugins/ardupilot_plugin/src/ArduPilotPlugin.cc
  plugins/ardupilot_plugin/src/SocketUDP.cc
  plugins/ardupilot_plugin/src/Util.cc)
target_include_directories(ArduPilotPlugin PRIVATE
  plugins/ardupilot_plugin/include
  ${RapidJSON_INCLUDE_DIRS})
target_link_libraries(ArduPilotPlugin PRIVATE gz-sim8::gz-sim8)
install(TARGETS ArduPilotPlugin DESTINATION lib/${PROJECT_NAME})

add_library(depth_converter SHARED src/depth_converter.cpp)
target_include_directories(depth_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(depth_converter PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS})

add_executable(depth_converter_node src/depth_converter_main.cpp)
target_link_libraries(depth_converter_node depth_converter)

add_library(imu_converter SHARED src/imu_converter.cpp)
target_include_directories(imu_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(imu_converter PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS})

add_executable(imu_converter_node src/imu_converter_main.cpp)
target_link_libraries(imu_converter_node imu_converter)

install(TARGETS depth_converter imu_converter
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS depth_converter_node imu_converter_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

get_filename_component(ARDUSUPRI_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../thirdparty/Ardusupri" REALPATH)

option(BUILD_ARDUSUB_SITL "Build ArduSub SITL with waf" ON)
if(BUILD_ARDUSUB_SITL)
  execute_process(
    COMMAND python3 -c "import em"
    RESULT_VARIABLE EM_RESULT
    OUTPUT_QUIET ERROR_QUIET)
  if(NOT EM_RESULT EQUAL 0)
    message(FATAL_ERROR "Missing Python module 'empy'. Run ./setup.sh first.")
  endif()

  if(NOT EXISTS "${ARDUSUPRI_DIR}/build/c4che/sitl_cache.py")
    execute_process(
      COMMAND python3 ./waf configure --board sitl
      WORKING_DIRECTORY "${ARDUSUPRI_DIR}"
      RESULT_VARIABLE WAF_CONFIGURE_RESULT)
    if(NOT WAF_CONFIGURE_RESULT EQUAL 0)
      message(FATAL_ERROR "waf configure failed in ${ARDUSUPRI_DIR}")
    endif()
  endif()

  add_custom_target(build_ardusub ALL
    COMMAND python3 ./waf sub
    WORKING_DIRECTORY "${ARDUSUPRI_DIR}"
    USES_TERMINAL)
endif()

configure_file(
  launch/pilot_sitl.launch.xml.in
  ${CMAKE_CURRENT_BINARY_DIR}/launch/pilot_sitl.launch.xml
  @ONLY)

install(
  PROGRAMS
    scripts/apriltag_sdf.py
    scripts/build_training_assets.py
    scripts/fpv_video_bridge.py
    scripts/generate_training_world.py
    scripts/ocean_current_pub.py
    scripts/pilot_grader.py
    scripts/pilot_gz_runner.py
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config models templates worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*~" EXCLUDE)
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*~" EXCLUDE
  PATTERN "*.in" EXCLUDE)
install(
  FILES ${CMAKE_CURRENT_BINARY_DIR}/launch/pilot_sitl.launch.xml
  DESTINATION share/${PROJECT_NAME}/launch)

# sitl.launch.xml finds sim_vehicle.py through share/rov_sim/ardusupri
install(CODE "execute_process(COMMAND ${CMAKE_COMMAND} -E create_symlink
  \"${ARDUSUPRI_DIR}\"
  \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/ardusupri\")")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
