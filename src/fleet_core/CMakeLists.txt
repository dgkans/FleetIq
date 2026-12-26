cmake_minimum_required(VERSION 3.22)
project(fleet_core VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
option(FLEET_CORE_SANITIZE "Build with address and undefined-behaviour sanitizers" OFF)

add_library(fleet_core
  src/assignment.cpp src/checker.cpp src/deadlock.cpp src/graph.cpp
  src/oracle.cpp src/planners.cpp src/space_time_astar.cpp src/zone_coordinator.cpp src/zone_geometry.cpp src/schedule.cpp
  src/job_book.cpp src/dispatch_sim.cpp)
target_compile_features(fleet_core PUBLIC cxx_std_17)
set_target_properties(fleet_core PROPERTIES CXX_EXTENSIONS OFF POSITION_INDEPENDENT_CODE ON)
target_compile_options(fleet_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
target_include_directories(fleet_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
if(FLEET_CORE_SANITIZE)
  target_compile_options(fleet_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(fleet_core PUBLIC -fsanitize=address,undefined)
endif()

add_executable(fleetiq_plan apps/fleetiq_plan.cpp)
target_link_libraries(fleetiq_plan PRIVATE fleet_core)
target_compile_options(fleetiq_plan PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(fleet_core_tests
    tests/test_graph.cpp tests/test_mapf.cpp tests/test_assignment.cpp tests/test_deadlock.cpp
    tests/test_zone.cpp tests/test_schedule.cpp tests/test_jobs.cpp)
  target_link_libraries(fleet_core_tests PRIVATE fleet_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(fleet_core_tests)
endif()

include(GNUInstallDirs)
install(TARGETS fleet_core EXPORT fleet_coreTargets ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS fleetiq_plan RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION include)
install(EXPORT fleet_coreTargets FILE fleet_coreConfig.cmake NAMESPACE fleet_core::
  DESTINATION ${CMAKE_INSTALL_DATADIR}/fleet_core/cmake)
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/fleet_core)
