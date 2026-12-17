cmake_minimum_required(VERSION 3.16)
project(robomini_servo_gimbal_host_tests C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

enable_testing()

add_executable(test_gimbal
  test_gimbal.c
  mocks/mock_hal.c
  ../app/servo.c
  ../app/gimbal_app.c
)

target_include_directories(test_gimbal PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/mocks
  ${CMAKE_CURRENT_SOURCE_DIR}/../app
)

if(MSVC)
  target_compile_options(test_gimbal PRIVATE /W4)
else()
  target_compile_options(test_gimbal PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(NOT MSVC)
  target_link_libraries(test_gimbal PRIVATE m)
endif()

add_test(NAME gimbal_host_tests COMMAND test_gimbal)
