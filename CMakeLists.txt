# TWSBR discrete LQR (Shinta). Self-contained project: components/ and main/ctrl_cycle.c,
# console.c, app_common.c are copies of TWSBR-Identification (2026-12-03).
cmake_minimum_required(VERSION 3.22)

set(PROJECT_VER "0.1.0")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Build only the components that main depends on
idf_build_set_property(MINIMAL_BUILD ON)
project(TWSBR-LQR)
