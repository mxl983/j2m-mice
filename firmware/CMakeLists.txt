cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2 CACHE STRING "Board")
if(NOT PICO_SDK_PATH)
  set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(j2m_fw C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(j2m_fw
  src/main.c
  src/tof.c
  src/imu.c
  src/platform.c
  vl53l5cx/vl53l5cx_api.c
)
target_include_directories(j2m_fw PRIVATE src vl53l5cx)
target_compile_options(j2m_fw PRIVATE -Wall -Wno-unused-function)
# Own USB product name, so the Pi finds this board and never a different Pico (e.g. a MicroPython one)
target_compile_definitions(j2m_fw PRIVATE USBD_PRODUCT="j2m-mouse")
target_link_libraries(j2m_fw pico_stdlib hardware_i2c hardware_spi hardware_pwm hardware_adc hardware_watchdog)

pico_enable_stdio_usb(j2m_fw 1)
pico_enable_stdio_uart(j2m_fw 0)
pico_add_extra_outputs(j2m_fw)
