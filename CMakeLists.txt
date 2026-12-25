# Copyright (C) 2026 t.mizukami -- GPL-3.0-or-later
cmake_minimum_required(VERSION 3.16)
project(ptz_camera_emulator LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Single source file, compiled as C++17 so Visual Studio uses its
# C++ compiler. The same file also builds as C11 with the Makefile.
set_source_files_properties(ptz_emulator.c PROPERTIES LANGUAGE CXX)
add_executable(ptz_emulator ptz_emulator.c)

if(MSVC)
  target_compile_options(ptz_emulator PRIVATE /W4 /utf-8)
  target_link_libraries(ptz_emulator PRIVATE ws2_32)
else()
  target_compile_options(ptz_emulator PRIVATE -Wall -Wextra)
  find_package(Threads REQUIRED)
  target_link_libraries(ptz_emulator PRIVATE Threads::Threads m)
endif()
