cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico_w)

# pico-sdk（2.2.0 で使用）。環境変数 PICO_SDK_PATH に SDK の場所を指定する
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(final_article C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_subdirectory(Pend_2026_Upper)
