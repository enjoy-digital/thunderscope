# SPDX-License-Identifier: BSD-2-Clause
#
# SoapySDR module for the Thunderscope (LiteX gateware, libthunderscope).
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>

cmake_minimum_required(VERSION 3.16)
project(SoapySDRThunderscope CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

########################################################################
## libthunderscope discovery (built in ../user: see build.sh)
########################################################################

set(THUNDERSCOPE_USER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../user CACHE PATH "Thunderscope software/user directory")

find_path(LIBTHUNDERSCOPE_INCLUDE_DIR thunderscope.h
          REQUIRED
          HINTS ${THUNDERSCOPE_USER_DIR}/libthunderscope
          NO_DEFAULT_PATH
)

# Static library (built with -fPIC, embeds liblitepcie): the module has no runtime dependency.
find_library(LIBTHUNDERSCOPE_STATIC_LIBRARY libthunderscope.a
             REQUIRED
             HINTS ${THUNDERSCOPE_USER_DIR}/libthunderscope
             NO_DEFAULT_PATH
)

include_directories(${LIBTHUNDERSCOPE_INCLUDE_DIR})

find_package(SoapySDR "0.8" REQUIRED)
find_package(Threads REQUIRED)

SOAPY_SDR_MODULE_UTIL(
    TARGET SoapyThunderscope
    SOURCES
        ThunderscopeDevice.cpp
        ThunderscopeStreaming.cpp
        ThunderscopeRegistration.cpp
    LIBRARIES ${LIBTHUNDERSCOPE_STATIC_LIBRARY} m Threads::Threads
)

# Keep the libthunderscope/liblitepcie symbols private to the module (other LitePCIe based modules
# can be loaded in the same process).
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(SoapyThunderscope PRIVATE -Wall -Wextra -Wno-unused-parameter)
    target_link_options(SoapyThunderscope PRIVATE -Wl,-Bsymbolic -Wl,--exclude-libs,ALL)
endif()
