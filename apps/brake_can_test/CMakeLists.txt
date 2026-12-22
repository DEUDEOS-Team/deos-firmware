cmake_minimum_required(VERSION 3.20.0)

set(DTC_OVERLAY_FILE
    "${CMAKE_CURRENT_LIST_DIR}/app.overlay"
    "${CMAKE_CURRENT_LIST_DIR}/boards/${BOARD}.overlay"
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(brake_can_test LANGUAGES C CXX)

target_include_directories(app PRIVATE include)

target_sources(app PRIVATE
    src/brake_logic.c
    src/main.cpp
)
