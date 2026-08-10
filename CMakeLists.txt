cmake_minimum_required(VERSION 3.20)

project(esp_fc_sitl LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON) # gnu++17, matches PlatformIO usage

option(ESPFC_SITL_FETCH_ARDUINOFAKE "Fetch ArduinoFake dependency from GitHub" ON)
set(ESPFC_SITL_ARDUINOFAKE_TAG "0.4.0" CACHE STRING "ArduinoFake git tag")
option(ESPFC_BUILD_GZ_BRIDGE "Build Gazebo UDP<->MAVLink bridge executable" ON)

include(FetchContent)

if(ESPFC_SITL_FETCH_ARDUINOFAKE)
  FetchContent_Declare(
    arduino_fake_src
    GIT_REPOSITORY https://github.com/FabioBatSilva/ArduinoFake.git
    GIT_TAG ${ESPFC_SITL_ARDUINOFAKE_TAG}
    GIT_SHALLOW TRUE
  )
  FetchContent_GetProperties(arduino_fake_src)
  if(NOT arduino_fake_src_POPULATED)
    FetchContent_Populate(arduino_fake_src)
  endif()
  set(ARDUINO_FAKE_DIR "${arduino_fake_src_SOURCE_DIR}")
else()
  set(ARDUINO_FAKE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ArduinoFake")
endif()

if(NOT EXISTS "${ARDUINO_FAKE_DIR}/src/ArduinoFake.cpp")
  message(FATAL_ERROR "ArduinoFake sources were not found at: ${ARDUINO_FAKE_DIR}")
endif()

file(GLOB ARDUINO_FAKE_SOURCES CONFIGURE_DEPENDS
  "${ARDUINO_FAKE_DIR}/src/*.cpp"
  "${ARDUINO_FAKE_DIR}/src/*.c"
  "${ARDUINO_FAKE_DIR}/src/fakeit/*.cpp"
  "${ARDUINO_FAKE_DIR}/src/arduino/*.cpp"
  "${ARDUINO_FAKE_DIR}/src/arduino/*.c"
)

add_library(ArduinoFake STATIC ${ARDUINO_FAKE_SOURCES})
target_include_directories(ArduinoFake PUBLIC
  "${ARDUINO_FAKE_DIR}/src"
  "${ARDUINO_FAKE_DIR}/src/fakeit"
  "${ARDUINO_FAKE_DIR}/src/arduino"
)

file(GLOB_RECURSE ESPFC_CORE_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/Espfc/src/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/EspWire/src/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/EscDriver/src/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/AHRS/src/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/betaflight/src/*.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/betaflight/src/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/printf/src/*.c"
)

# Firmware sources as a library, so the SITL executable and the host test
# binaries compile them exactly once and identically.
add_library(espfc_core STATIC ${ESPFC_CORE_SOURCES})

target_compile_definitions(espfc_core PUBLIC
  UNIT_TEST
  ESPFC_SITL
  NO_GLOBAL_INSTANCES
  IRAM_ATTR=
)

target_compile_options(espfc_core PRIVATE
  -Wall
)

target_include_directories(espfc_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/Espfc/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/EspWire/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/EscDriver/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/MultiButton/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/AHRS/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/betaflight/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/printf/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/Gps/src"
)

target_link_libraries(espfc_core PUBLIC
  ArduinoFake
  m
)

add_executable(espfc_sitl
  "${CMAKE_CURRENT_SOURCE_DIR}/src/sitl_fake_bootstrap.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/sitl_main.cpp"
)

target_compile_options(espfc_sitl PRIVATE
  -Wall
)

target_link_libraries(espfc_sitl PRIVATE espfc_core)

if(ESPFC_BUILD_GZ_BRIDGE)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GZ_TRANSPORT13 REQUIRED IMPORTED_TARGET gz-transport13)
  pkg_check_modules(GZ_MSGS10 REQUIRED IMPORTED_TARGET gz-msgs10)

  add_executable(espfc_gz_bridge
    "${CMAKE_CURRENT_SOURCE_DIR}/sim/bridge/espfc_gz_bridge.cpp"
  )

  target_compile_options(espfc_gz_bridge PRIVATE
    -Wall
  )

  target_link_libraries(espfc_gz_bridge PRIVATE
    PkgConfig::GZ_TRANSPORT13
    PkgConfig::GZ_MSGS10
  )
endif()

# ---------------------------------------------------------------------------
# Host unit tests
#
# These are the tests for fork-specific work (estimators, controllers, MAVLink).
# They build against espfc_core with the SITL target, and run under ctest.
# The PlatformIO tests in test/ are upstream's and still run via `pio test -e native`.
# ---------------------------------------------------------------------------
option(ESPFC_BUILD_TESTS "Build host unit tests" ON)

if(ESPFC_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
