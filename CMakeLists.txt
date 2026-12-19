cmake_minimum_required(VERSION 3.20)
project(robot_sim LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Threads REQUIRED)
add_library(robot_sim_core src/bus.cpp src/vm.cpp src/simulation.cpp src/peripheral_bridge.cpp)
target_link_libraries(robot_sim_core PRIVATE Threads::Threads)
target_include_directories(robot_sim_core PUBLIC include)
target_compile_features(robot_sim_core PUBLIC cxx_std_20)
option(ROBOT_ENABLE_JIT "Enable the x86-64 Wasm JIT when AsmJit is available" ON)
set(ROBOT_ASMJIT_SOURCE_DIR "" CACHE PATH "Optional path to an AsmJit source checkout")
if(ROBOT_ENABLE_JIT AND CMAKE_SIZEOF_VOID_P EQUAL 8 AND
   CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|amd64|x86_64|X86_64)$" AND
   NOT CMAKE_GENERATOR_PLATFORM MATCHES "^[Aa][Rr][Mm]")
  if(NOT ROBOT_ASMJIT_SOURCE_DIR AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/asmjit/CMakeLists.txt")
    set(ROBOT_ASMJIT_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/asmjit")
  endif()
  if(ROBOT_ASMJIT_SOURCE_DIR)
    set(ASMJIT_STATIC ON)
    add_subdirectory("${ROBOT_ASMJIT_SOURCE_DIR}" asmjit EXCLUDE_FROM_ALL)
  else()
    find_package(asmjit CONFIG QUIET)
  endif()
  if(TARGET asmjit::asmjit)
    set(ROBOT_HAS_JIT ON)
    target_link_libraries(robot_sim_core PRIVATE asmjit::asmjit)
    target_compile_definitions(robot_sim_core PRIVATE ROBOT_HAS_JIT=1)
    message(STATUS "robot_sim: x86-64 Wasm JIT enabled")
  else()
    message(STATUS "robot_sim: AsmJit unavailable, using the Wasm interpreter")
  endif()
endif()
add_executable(robot_sim_cli src/main.cpp src/cli_scenario.cpp)
target_link_libraries(robot_sim_cli PRIVATE robot_sim_core)
add_executable(robot_sim_bench tests/throughput.cpp)
target_link_libraries(robot_sim_bench PRIVATE robot_sim_core)
if(MSVC)
  target_compile_options(robot_sim_core PRIVATE $<$<CONFIG:Release>:/Z7>)
  target_compile_options(robot_sim_bench PRIVATE $<$<CONFIG:Release>:/Z7>)
  target_link_options(robot_sim_bench PRIVATE
    "$<$<CONFIG:Release>:/DEBUG:FULL;/OPT:REF;/OPT:ICF>")
endif()
include(CTest)
if(BUILD_TESTING)
  add_executable(robot_sim_tests tests/core.cpp)
  target_link_libraries(robot_sim_tests PRIVATE robot_sim_core)
  if(ROBOT_HAS_JIT)
    target_compile_definitions(robot_sim_tests PRIVATE ROBOT_TEST_HAS_JIT=1)
  endif()
  add_test(NAME core COMMAND robot_sim_tests)
  add_executable(robot_bridge_tests tests/peripheral_bridge.cpp)
  target_link_libraries(robot_bridge_tests PRIVATE robot_sim_core)
  add_test(NAME peripheral_bridge COMMAND robot_bridge_tests)
  add_test(NAME help COMMAND robot_sim_cli --help)
  add_test(NAME cli_replay COMMAND "${CMAKE_COMMAND}"
    "-DCLI=$<TARGET_FILE:robot_sim_cli>" "-DFIXTURE=$<TARGET_FILE:robot_sim_tests>"
    "-DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/cli-test"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/cli_replay.cmake")
endif()


option(ROBOT_TEST_C_GUEST "Build and test the Clang WASM guest" OFF)
if(BUILD_TESTING AND ROBOT_TEST_C_GUEST)
  find_program(ROBOT_CLANG NAMES clang REQUIRED)
  set(guest "${CMAKE_CURRENT_BINARY_DIR}/controller.wasm")
  add_custom_command(OUTPUT "${guest}"
    COMMAND "${CMAKE_COMMAND}" "-DCLANG=${ROBOT_CLANG}"
      "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/examples/controller.c"
      "-DOUTPUT=${guest}" -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk/c/build_guest.cmake"
    DEPENDS examples/controller.c sdk/c/robot_mmio.h sdk/c/build_guest.cmake
    VERBATIM)
  add_custom_target(robot_c_guest ALL DEPENDS "${guest}")
  add_dependencies(robot_bridge_tests robot_c_guest)
  add_test(NAME c_peripheral_bridge COMMAND robot_bridge_tests "${guest}")
  add_test(NAME c_guest COMMAND "${CMAKE_COMMAND}" "-DCLI=$<TARGET_FILE:robot_sim_cli>"
    "-DMODULE=${guest}" -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/c_guest.cmake")
  set(runtime_guest "${CMAKE_CURRENT_BINARY_DIR}/runtime.wasm")
  add_custom_command(OUTPUT "${runtime_guest}"
    COMMAND "${CMAKE_COMMAND}" "-DCLANG=${ROBOT_CLANG}"
      "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/examples/runtime.c"
      -DROBOT_USE_CRT=ON
      "-DOUTPUT=${runtime_guest}" -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk/c/build_guest.cmake"
    DEPENDS examples/runtime.c sdk/c/robot_mmio.h sdk/c/build_guest.cmake
      sdk/c/crt.c sdk/c/string.h
    VERBATIM)
  add_custom_target(robot_c_runtime ALL DEPENDS "${runtime_guest}")
  set(driver_guests)
  foreach(example IN ITEMS mock_devices uart_driver irq)
    set(module "${CMAKE_CURRENT_BINARY_DIR}/${example}.wasm")
    add_custom_command(OUTPUT "${module}"
      COMMAND "${CMAKE_COMMAND}" "-DCLANG=${ROBOT_CLANG}"
        "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/examples/${example}.c"
        "-DOUTPUT=${module}" -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk/c/build_guest.cmake"
      DEPENDS examples/${example}.c sdk/c/robot_mmio.h sdk/c/robot_irq.h sdk/c/robot_serial.h
        sdk/c/robot_devices.h sdk/c/build_guest.cmake include/robot_sim/mock_registers.h
      VERBATIM)
    list(APPEND driver_guests "${module}")
  endforeach()
  add_custom_target(robot_driver_guests DEPENDS ${driver_guests})
  set(wait_guests)
  set(stress_guests)
  foreach(guest IN ITEMS wait_poll wait_irq stress_ram stress_control stress_mmio)
    set(module "${CMAKE_CURRENT_BINARY_DIR}/${guest}.wasm")
    add_custom_command(OUTPUT "${module}"
      COMMAND "${CMAKE_COMMAND}" "-DCLANG=${ROBOT_CLANG}"
        "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/tests/${guest}.c"
        "-DOUTPUT=${module}" -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk/c/build_guest.cmake"
      DEPENDS tests/${guest}.c sdk/c/robot_mmio.h sdk/c/build_guest.cmake
      VERBATIM)
    if(guest MATCHES "^wait_")
      list(APPEND wait_guests "${module}")
    else()
      list(APPEND stress_guests "${module}")
    endif()
  endforeach()
  add_custom_target(robot_wait_guests DEPENDS ${wait_guests})
  add_custom_target(robot_stress_guests DEPENDS ${stress_guests})
  add_executable(robot_wait_bench tests/wait_bench.cpp)
  target_link_libraries(robot_wait_bench PRIVATE robot_sim_core)
  add_dependencies(robot_wait_bench robot_wait_guests)
  add_executable(robot_mock_device_tests tests/mock_devices.cpp)
  target_link_libraries(robot_mock_device_tests PRIVATE robot_sim_core)
  add_dependencies(robot_mock_device_tests robot_driver_guests)
  add_test(NAME c_mock_devices COMMAND robot_mock_device_tests ${driver_guests})
  foreach(driver IN ITEMS radio_driver range_driver multi_controller)
    set(module "${CMAKE_CURRENT_BINARY_DIR}/${driver}.wasm")
    set(device_header sdk/c/robot_sensors.h)
    if(driver STREQUAL "radio_driver")
      set(device_header sdk/c/robot_radio.h)
    endif()
    add_custom_command(OUTPUT "${module}"
      COMMAND "${CMAKE_COMMAND}" "-DCLANG=${ROBOT_CLANG}"
        "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/tests/${driver}.c"
        "-DOUTPUT=${module}" -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk/c/build_guest.cmake"
      DEPENDS tests/${driver}.c ${device_header} include/robot_sim/sensor_registers.h
        sdk/c/robot_serial.h sdk/c/robot_irq.h sdk/c/robot_mmio.h sdk/c/build_guest.cmake
      VERBATIM)
    list(APPEND protocol_guests "${module}")
  endforeach()
  add_custom_target(robot_protocol_guests DEPENDS ${protocol_guests})
  add_dependencies(robot_mock_device_tests robot_protocol_guests)
  add_test(NAME c_radio_driver COMMAND robot_mock_device_tests --radio
    "${CMAKE_CURRENT_BINARY_DIR}/radio_driver.wasm")
  add_test(NAME c_range_driver COMMAND robot_mock_device_tests --range
    "${CMAKE_CURRENT_BINARY_DIR}/range_driver.wasm")
  add_test(NAME c_multi_controller COMMAND robot_mock_device_tests --multi-controller
    "${CMAKE_CURRENT_BINARY_DIR}/multi_controller.wasm")
  find_package(Python3 3.10 QUIET COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    set(python_c "${CMAKE_CURRENT_BINARY_DIR}/python_robot.c")
    set(python_guest "${CMAKE_CURRENT_BINARY_DIR}/python_robot.wasm")
    add_custom_command(OUTPUT "${python_guest}"
      BYPRODUCTS "${python_c}"
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/sdk/python/compile_guest.py"
        "${CMAKE_CURRENT_SOURCE_DIR}/examples/python_robot.py" -o "${python_c}"
      COMMAND "${CMAKE_COMMAND}" "-DCLANG=${ROBOT_CLANG}" "-DSOURCE=${python_c}"
        "-DOUTPUT=${python_guest}" -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk/c/build_guest.cmake"
      DEPENDS sdk/python/compile_guest.py examples/python_robot.py sdk/c/build_guest.cmake
        sdk/c/robot_python.h sdk/c/robot_devices.h sdk/c/robot_serial.h sdk/c/robot_irq.h
        sdk/c/robot_mmio.h include/robot_sim/mock_registers.h
      VERBATIM)
    add_custom_target(robot_python_guest DEPENDS "${python_guest}")
    add_dependencies(robot_mock_device_tests robot_python_guest)
    add_test(NAME python_guest COMMAND robot_mock_device_tests "${python_guest}")
  endif()
  add_test(NAME c_runtime COMMAND robot_sim_cli test "${runtime_guest}" --ticks 2
    --ram-pages 2 --expect-status 2 --expect-commands 1)
endif()
