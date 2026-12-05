cmake_minimum_required(VERSION 3.20)
project(vsecsim_can_signal_replay VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(VSECSIM_REPLAY_BUILD_TESTS "Build CAN signal replay tests" ON)
option(VSECSIM_REPLAY_BUILD_CLI "Build the can_signal_replay command-line tool" ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)

add_library(vsecsim_can_replay
  src/Json.cpp
  src/CanFrame.cpp
  src/Dbc.cpp
  src/ConfigurationModule.cpp
  src/SourceAdapters.cpp
  src/SignalNormalizerAndGrouper.cpp
  src/DbcSignalToCanFrameEncoder.cpp
  src/CanTransport.cpp
  src/SocketCanTransport.cpp   # compiles to nothing outside Linux
  src/SocketCanSource.cpp      # can_live SocketCAN reader; nothing outside Linux
  src/CanOutputAdapter.cpp
  src/ReplayScheduler.cpp
  src/SessionReport.cpp
  src/SignalReplay.cpp
)
add_library(vsecsim::can_replay ALIAS vsecsim_can_replay)
target_include_directories(vsecsim_can_replay PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(vsecsim_can_replay PUBLIC Threads::Threads)

if(MSVC)
  target_compile_options(vsecsim_can_replay PRIVATE /W4 /permissive- /utf-8)
  target_compile_definitions(vsecsim_can_replay PUBLIC _CRT_SECURE_NO_WARNINGS NOMINMAX)
else()
  target_compile_options(vsecsim_can_replay PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
endif()

# GCC < 9 needs stdc++fs for <filesystem>
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9.0)
  target_link_libraries(vsecsim_can_replay PUBLIC stdc++fs)
endif()

# ---------------------------------------------------------------- Gateway ECU
# Reuses the replay library's shared building blocks (JSON, CanFrame, DBC,
# LoopbackBus) so both components speak the same in-process bus.
add_library(vsecsim_gateway
  src/gateway/GatewayMessage.cpp
  src/gateway/NetworkInterface.cpp
  src/gateway/SocketCanInterface.cpp   # compiles to nothing outside Linux
  src/gateway/RoutingConfiguration.cpp
  src/gateway/EventAndRouteLogger.cpp
  src/gateway/FrameParser.cpp
  src/gateway/SecurityChecks.cpp
  src/gateway/RoutingEngine.cpp
  src/gateway/MessageTransformation.cpp
  src/gateway/GatewayAdapters.cpp
  src/gateway/DestinationQueues.cpp
  src/gateway/Gateway.cpp
)
add_library(vsecsim::gateway ALIAS vsecsim_gateway)
target_link_libraries(vsecsim_gateway PUBLIC vsecsim::can_replay)
if(MSVC)
  target_compile_options(vsecsim_gateway PRIVATE /W4 /permissive- /utf-8)
else()
  target_compile_options(vsecsim_gateway PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
endif()

if(VSECSIM_REPLAY_BUILD_CLI)
  add_executable(can_signal_replay apps/can_signal_replay.cpp)
  target_link_libraries(can_signal_replay PRIVATE vsecsim::can_replay)
  # Replay + Gateway integration (SignalReplay output_can_frame -> Gateway RxPort)
  add_executable(vehicle_sim apps/vehicle_sim.cpp)
  target_link_libraries(vehicle_sim PRIVATE vsecsim::gateway)
  # Headless ICSim cluster view (decodes 0x244 / 0x188 / 0x19B like ICSim)
  add_executable(icsim_monitor apps/icsim_monitor.cpp)
  target_include_directories(icsim_monitor PRIVATE apps)
  target_link_libraries(icsim_monitor PRIVATE vsecsim::gateway)
endif()

if(VSECSIM_REPLAY_BUILD_TESTS)
  enable_testing()
  add_executable(can_replay_tests tests/test_main.cpp)
  target_link_libraries(can_replay_tests PRIVATE vsecsim::can_replay)
  target_compile_definitions(can_replay_tests PRIVATE
    VSECSIM_EXAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/examples")
  add_test(NAME can_replay_tests COMMAND can_replay_tests)
  add_executable(gateway_tests tests/gateway_tests.cpp)
  target_link_libraries(gateway_tests PRIVATE vsecsim::gateway)
  target_include_directories(gateway_tests PRIVATE apps)
  target_compile_definitions(gateway_tests PRIVATE
    VSECSIM_EXAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/examples")
  add_test(NAME gateway_tests COMMAND gateway_tests)
  # Live CAN stream: replay reads a bus and streams to the Gateway (in-process buses in CI)
  add_executable(live_stream_tests tests/live_stream_tests.cpp)
  target_link_libraries(live_stream_tests PRIVATE vsecsim::gateway)
  target_include_directories(live_stream_tests PRIVATE apps)
  target_compile_definitions(live_stream_tests PRIVATE
    VSECSIM_EXAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/examples")
  add_test(NAME live_stream_tests COMMAND live_stream_tests)
  if(VSECSIM_REPLAY_BUILD_CLI)
    add_test(NAME cli_validate_example
             COMMAND can_signal_replay --config ${CMAKE_CURRENT_SOURCE_DIR}/examples/replay_config.json --validate-only)
    add_test(NAME vehicle_sim_validate_example
             COMMAND vehicle_sim --replay-config ${CMAKE_CURRENT_SOURCE_DIR}/examples/replay_config.json
                     --gateway-config ${CMAKE_CURRENT_SOURCE_DIR}/examples/gateway_config.json --validate-only)
    foreach(gw gateway_icsim gateway_icsim_controls)
      add_test(NAME vehicle_sim_validate_${gw}
               COMMAND vehicle_sim --replay-config ${CMAKE_CURRENT_SOURCE_DIR}/examples/icsim/replay_icsim.json
 --gateway-config ${CMAKE_CURRENT_SOURCE_DIR}/examples/icsim/${gw}.json --validate-only)
    endforeach()
    add_test(NAME vehicle_sim_validate_icsim_controls_live
             COMMAND vehicle_sim --replay-config ${CMAKE_CURRENT_SOURCE_DIR}/examples/icsim_controls/replay_icsim_controls.json
                     --gateway-config ${CMAKE_CURRENT_SOURCE_DIR}/examples/icsim_controls/gateway_icsim_controls_live.json
                     --validate-only)
  endif()
endif()

install(TARGETS vsecsim_can_replay vsecsim_gateway EXPORT vsecsimTargets ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
if(VSECSIM_REPLAY_BUILD_CLI)
  install(TARGETS can_signal_replay vehicle_sim icsim_monitor RUNTIME DESTINATION bin)
endif()
