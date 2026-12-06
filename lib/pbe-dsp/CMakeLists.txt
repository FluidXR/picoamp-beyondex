cmake_minimum_required(VERSION 3.13)

# Built on its own (host unit tests): provide the project scaffolding that the
# upstream phantom-bass monorepo's top-level CMakeLists.txt otherwise supplies.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(pbe-dsp LANGUAGES C)
  set(CMAKE_C_STANDARD 11)
  option(BUILD_TESTING "Build unit tests" OFF)
  if(BUILD_TESTING)
    enable_testing()
    list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
    find_package(Unity REQUIRED)
  endif()
endif()

add_library(pbe-dsp STATIC
  pbe-dsp.c
  cross-over.c
  full-wave-integrator.c
  band-pass.c
  select-columns.c
  concat-columns.c
)
target_include_directories(pbe-dsp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/pbe-dsp>
)
target_link_libraries(pbe-dsp PUBLIC m)

include(GNUInstallDirs)
install(TARGETS pbe-dsp ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES
  pbe-dsp.h
  cross-over.h
  full-wave-integrator.h
  band-pass.h
  select-columns.h
  concat-columns.h
  fixed-math.h
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/pbe-dsp
)

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
