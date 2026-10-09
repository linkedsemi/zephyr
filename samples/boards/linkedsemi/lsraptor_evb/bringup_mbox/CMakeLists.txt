# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(bringup_mbox)

if(CONFIG_MBOX_MODE_ECHO)
  target_sources(app PRIVATE src/uart8_route.c)
  target_sources(app PRIVATE src/echo.c)
elseif(CONFIG_MBOX_MODE_REGIONC)
  target_sources(app PRIVATE src/region_c_vuart.c)
else()
  target_sources(app PRIVATE src/uart8_route.c)
  target_sources(app PRIVATE src/main.c)
endif()
