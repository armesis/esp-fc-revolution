# Host unit tests, run via ctest.

option(ESPFC_TESTS_FETCH_UNITY "Fetch Unity test framework from GitHub" ON)

if(ESPFC_TESTS_FETCH_UNITY)
  FetchContent_Declare(
    unity_src
    GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
    GIT_TAG v2.6.0
    GIT_SHALLOW TRUE
  )
  FetchContent_GetProperties(unity_src)
  if(NOT unity_src_POPULATED)
    FetchContent_Populate(unity_src)
  endif()
  set(UNITY_DIR "${unity_src_SOURCE_DIR}")
else()
  set(UNITY_DIR "${CMAKE_SOURCE_DIR}/third_party/Unity")
endif()

if(NOT EXISTS "${UNITY_DIR}/src/unity.c")
  message(FATAL_ERROR "Unity sources were not found at: ${UNITY_DIR}")
endif()

add_library(unity STATIC "${UNITY_DIR}/src/unity.c")
target_include_directories(unity PUBLIC "${UNITY_DIR}/src")
target_compile_definitions(unity PUBLIC UNITY_INCLUDE_DOUBLE)

add_library(host_test_support STATIC
  "${CMAKE_CURRENT_SOURCE_DIR}/support/HostTest.cpp"
)
target_include_directories(host_test_support PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/support")
target_link_libraries(host_test_support PUBLIC espfc_core unity)

# espfc_add_test(<name>)  ->  builds tests/test_<name>.cpp and registers it
function(espfc_add_test name)
  add_executable(test_${name} "${CMAKE_CURRENT_SOURCE_DIR}/test_${name}.cpp")
  target_compile_options(test_${name} PRIVATE -Wall)
  target_link_libraries(test_${name} PRIVATE host_test_support)
  add_test(NAME ${name} COMMAND test_${name})
endfunction()

espfc_add_test(altitude_estimator)
espfc_add_test(alt_controller)
espfc_add_test(mavlink_codec)
