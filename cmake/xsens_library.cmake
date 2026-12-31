# Finds the library of Xsens (Xsens Device API, "XDA"). It sets XSENS_INCLUDE_DIR, XSENS_LIBRARY_DIR,
# XSENS_DEVICE_LIBRARY and XSENS_TYPES_LIBRARY.
#
# The standard is the MT SDK 2022.2, the version for the Awinda.
#   without an option      /usr/local/xsens, where its installer puts it
#   -DXSENS_SDK_DIR=/path  another folder, with include and lib in it
#   -DXSENS_SDK_DIR=/usr   the copy in the package xsens-xme-sdk (2026), never tried with a station

set(XSENS_SDK_DIR "$ENV{XSENS_SDK_DIR}" CACHE PATH "Folder of the Xsens Device API")

set(_xsens_dir "${XSENS_SDK_DIR}")
if(NOT _xsens_dir)
    set(_xsens_dir /usr/local/xsens)
endif()

# Never kept from the last run: headers and library must be of one version.
unset(XSENS_INCLUDE_DIR CACHE)
unset(XSENS_DEVICE_LIBRARY CACHE)
unset(XSENS_TYPES_LIBRARY CACHE)
find_path(XSENS_INCLUDE_DIR xsensdeviceapi.h
    PATHS ${_xsens_dir}/include PATH_SUFFIXES xsens NO_DEFAULT_PATH)
find_library(XSENS_DEVICE_LIBRARY NAMES xsensdeviceapi64 xsensdeviceapi
    PATHS ${_xsens_dir}/lib PATH_SUFFIXES xsens NO_DEFAULT_PATH)
find_library(XSENS_TYPES_LIBRARY NAMES xstypes64 xstypes
    PATHS ${_xsens_dir}/lib PATH_SUFFIXES xsens NO_DEFAULT_PATH)

if(NOT XSENS_INCLUDE_DIR OR NOT XSENS_DEVICE_LIBRARY OR NOT XSENS_TYPES_LIBRARY)
    message(FATAL_ERROR
        "The library of Xsens is not in ${_xsens_dir}. It is free, but it must be downloaded from "
        "Xsens: see README.md. Then give its folder with -DXSENS_SDK_DIR=... , or with the variable "
        "XSENS_SDK_DIR. For checks without a station, -DWITH_XDA=OFF builds without it.")
endif()
get_filename_component(XSENS_LIBRARY_DIR ${XSENS_DEVICE_LIBRARY} DIRECTORY)
message(STATUS "Library of Xsens: ${XSENS_DEVICE_LIBRARY}")
