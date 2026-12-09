cmake_minimum_required(VERSION 3.22)
project(WiSim LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
list(APPEND CMAKE_PREFIX_PATH "$ENV{QTDIR}")
if(MINGW)
  list(APPEND CMAKE_PREFIX_PATH "${PROJECT_SOURCE_DIR}/deps/qt/6.8.3/mingw_64")
endif()
find_package(Qt6 6.2 REQUIRED COMPONENTS Widgets OpenGLWidgets OpenGL)
find_path(EIGEN_INCLUDE_DIR Eigen/Dense HINTS "${PROJECT_SOURCE_DIR}/deps/eigen" PATH_SUFFIXES eigen3 REQUIRED)
add_library(RobotKinematics SHARED native/RobotKinematics/robot_kinematics.cpp)
target_include_directories(RobotKinematics PRIVATE "${EIGEN_INCLUDE_DIR}" PUBLIC native/RobotKinematics)
target_compile_definitions(RobotKinematics PRIVATE ROBOT_KINEMATICS_EXPORTS)
set_target_properties(RobotKinematics PROPERTIES PREFIX "")
qt_add_executable(WiSim WIN32 src/qt/main.cpp src/qt/robot.cpp src/qt/viewport.cpp)
target_link_libraries(WiSim PRIVATE Qt6::Widgets Qt6::OpenGLWidgets Qt6::OpenGL RobotKinematics)
if(MSVC)
  target_compile_options(WiSim PRIVATE /utf-8)
endif()
add_custom_command(TARGET WiSim POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/data/robot" "$<TARGET_FILE_DIR:WiSim>/data/robot"
  COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/data/cad/FANUC-M-710iC-70/visual_stl" "$<TARGET_FILE_DIR:WiSim>/data/cad/FANUC-M-710iC-70/visual_stl"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${PROJECT_SOURCE_DIR}/data/cad/FANUC-M-710iC-70/LICENSE-Apache-2.0.txt" "$<TARGET_FILE_DIR:WiSim>/data/cad/FANUC-M-710iC-70/"
  VERBATIM)

include(CTest)
if(BUILD_TESTING)
  add_executable(qt_pose_check tests/qt_pose_check.cpp src/qt/robot.cpp)
  target_include_directories(qt_pose_check PRIVATE src/qt)
  target_link_libraries(qt_pose_check PRIVATE Qt6::Gui RobotKinematics)
  add_test(NAME fanuc_base_pose COMMAND qt_pose_check)
  set_tests_properties(fanuc_base_pose PROPERTIES ENVIRONMENT_MODIFICATION
    "PATH=path_list_prepend:$<TARGET_FILE_DIR:Qt6::Core>")
endif()
