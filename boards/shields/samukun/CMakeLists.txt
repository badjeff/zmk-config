# Copyright (c) 2025 The ZMK Contributors
# SPDX-License-Identifier: MIT

zephyr_library()

dt_comp_path(zip_ping_paths COMPATIBLE "zmk,input-processor-ping")
if(DEFINED zip_ping_paths)
  target_sources(app PRIVATE input_processor_ping.c)
endif()

zephyr_include_directories(include)
