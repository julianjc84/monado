# Copyright 2026, OpenLeap.
# SPDX-License-Identifier: BSL-1.0

add_executable(leap_open_ht leap_open_ht_main.c)

target_link_libraries(
	leap_open_ht
	PRIVATE
		xrt-interfaces
		aux_os
		aux_util
		aux_math
		aux_tracking
		drv_leap_open
		drv_ht
	)

# driver interface headers (leap_open_interface.h, ht_interface.h)
target_include_directories(leap_open_ht PRIVATE ${CMAKE_SOURCE_DIR}/src/xrt/drivers)
