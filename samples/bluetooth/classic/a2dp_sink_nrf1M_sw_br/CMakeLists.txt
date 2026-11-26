cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(a2dp_sink_nrf1M_sw_br)

file(GLOB app_sources CONFIGURE_DEPENDS src/*.c)
if(BR_NO_SEC)
  list(FILTER app_sources EXCLUDE REGEX "br_sec\.c$")
endif()
target_sources(app PRIVATE ${app_sources})

target_compile_options(app PRIVATE -O2)



