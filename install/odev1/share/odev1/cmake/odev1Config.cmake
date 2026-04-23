# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_odev1_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED odev1_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(odev1_FOUND FALSE)
  elseif(NOT odev1_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(odev1_FOUND FALSE)
  endif()
  return()
endif()
set(_odev1_CONFIG_INCLUDED TRUE)

# output package information
if(NOT odev1_FIND_QUIETLY)
  message(STATUS "Found odev1: 0.0.0 (${odev1_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'odev1' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT odev1_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(odev1_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${odev1_DIR}/${_extra}")
endforeach()
