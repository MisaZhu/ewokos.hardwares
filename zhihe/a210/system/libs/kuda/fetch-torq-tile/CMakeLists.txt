# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18...3.30)
project(a210_torq_tile NONE)

include(FetchContent)

# Fetch only the sources. compile_torq.py cross-compiles the selected RVV
# kernels, so skip the upstream CMake project and its host dependencies.
FetchContent_Declare(torq_tile
    GIT_REPOSITORY https://github.com/XUANTIE-RV/torq-tile.git
    GIT_TAG e3fccdf5464c91ba0e2a59bc29b6b912247a81f2 # v1.0.0
    UPDATE_DISCONNECTED TRUE
    SOURCE_DIR "${CMAKE_CURRENT_BINARY_DIR}/src"
    SOURCE_SUBDIR ewokos_source_only
)
FetchContent_MakeAvailable(torq_tile)
