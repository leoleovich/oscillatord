cmake_minimum_required(VERSION 3.20)
find_package(PkgConfig)

set(PROJECT_NAME "oscillatord")

# the version is the vX.Y.Z tag: packaging passes it as PACKAGE_VERSION, a checkout asks git
if(NOT PACKAGE_VERSION)
    execute_process(COMMAND git describe --tags --abbrev=0 --match "v[0-9]*"
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE PACKAGE_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE)
endif()
string(REGEX REPLACE "^v" "" PACKAGE_VERSION "${PACKAGE_VERSION}")
if(NOT PACKAGE_VERSION MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "No version: pass -DPACKAGE_VERSION=X.Y.Z or build from a checkout with a vX.Y.Z tag, got '${PACKAGE_VERSION}'")
endif()
message("${PROJECT_NAME} version is ${PACKAGE_VERSION}")
STRING(REGEX REPLACE "^([0-9]+)\\.[0-9]+\\.[0-9]+" "\\1" VERSION_MAJOR "${PACKAGE_VERSION}")
STRING(REGEX REPLACE "^[0-9]+\\.([0-9])+\\.[0-9]+" "\\1" VERSION_MINOR "${PACKAGE_VERSION}")
STRING(REGEX REPLACE "^[0-9]+\\.[0-9]+\\.([0-9]+)" "\\1" VERSION_PATCH "${PACKAGE_VERSION}")
set(PACKAGE_NAME "lib${PROJECT_NAME}")
set(PACKAGE_DESCRIPTION_SUMMARY "Oscillator disciplining daemon.")
set(CMAKE_C_STANDARD 11)

project(${PROJECT_NAME} C)
include(GNUInstallDirs)

find_package(PkgConfig REQUIRED)
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

pkg_check_modules(oscillator-disciplining REQUIRED liboscillator-disciplining)
pkg_check_modules(ubloxcfg REQUIRED ubloxcfg ff)
pkg_check_modules(json-c REQUIRED json-c)

ADD_DEFINITIONS( -DPACKAGE_VERSION=\"${PACKAGE_VERSION}\" )

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/common/)
include_directories(${oscillator-disciplining_INCLUDE_DIRS})
include_directories(${ubloxcfg_INCLUDE_DIRS})

add_definitions("
    -O0
    -Wall
    -Wextra
    -Wformat=2
    -Wunused-variable
    -Wunused-function
    -Wold-style-definition
    -Wstrict-prototypes
    -Wno-unused-parameter
    -Wno-address-of-packed-member
    -Wmissing-declarations
    -Wmissing-prototypes
    -Wpointer-arith
    -DLOG_USE_COLOR")
add_definitions("-D_GNU_SOURCE")
add_definitions("-DOD_REVISION=\"${PACKAGE_VERSION}\"")

add_subdirectory(src)
add_subdirectory(systemd)
add_subdirectory(tests)
add_subdirectory(tests_production)
add_subdirectory(utils)
