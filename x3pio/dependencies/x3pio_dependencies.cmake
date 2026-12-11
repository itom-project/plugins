# Provides Xerces-C++ and CodeSynthesis XSD for the x3pio plugin.
#
# If X3PIO_BUILD_XSD_XERCES is ON (default), both are built from source by the
# ExternalProject superbuild in this directory (see CMakeLists.txt) and installed into
# X3PIO_XSD_XERCES_DIR. This is done at configure time (only if the installation is not
# complete yet), since FindXerces.cmake and FindXsd.cmake need the installed files. The
# variables of FindXerces.cmake and FindXsd.cmake are then set to this installation.
#
# If X3PIO_BUILD_XSD_XERCES is OFF, an installed XSD / Xerces-C (e.g. the binary
# packages of CodeSynthesis, environment variable XSD_ROOT) is searched as before.
#
# Requirements of the build (see the README of the externals): internet access (git,
# download.build2.org, pkg.cppget.org) and a C++ compiler. The first configuration takes
# some time (bootstrap of build2, build of XSD and Xerces-C).

option(X3PIO_BUILD_XSD_XERCES
  "Build Xerces-C++ and CodeSynthesis XSD (with the build2 toolchain) for x3pio from source at configure time, if they are not installed in X3PIO_XSD_XERCES_DIR yet." ON)

set(X3PIO_XERCES_VERSION 3.3.0)
set(X3PIO_XSD_VERSION 4.2.0)
set(X3PIO_BUILD2_VERSION 0.18.1)
# SHA256 of build2-toolchain-<version>.tar.xz and build2-baseutils-<version>-x86_64-windows.zip
# (see the .sha256 files at https://download.build2.org/<version>/)
set(X3PIO_BUILD2_TOOLCHAIN_SHA256 a5f3eab9d4522bc22704899593dd6c7013349a1b8c37278c8b2321073e25ff16)
set(X3PIO_BUILD2_BASEUTILS_SHA256 894603fb64c0d4c405d6d6d33be60a1f8f78e8a8446d869387b3794ee38f6631)
# build2 package repository and the fingerprint of its certificate
set(X3PIO_CPPGET_REPOSITORY https://pkg.cppget.org/1/stable)
set(X3PIO_CPPGET_FINGERPRINT 70:64:FE:E4:E0:F3:60:F1:B4:51:E1:FA:12:5C:E0:B3:DB:DF:96:33:39:B9:2E:E5:C2:68:63:4C:A6:47:39:43)

if(X3PIO_BUILD_XSD_XERCES)
  if(EXTERNAL_INSTALL_ROOT AND EXTERNAL_PLATFORM_NAME)
    # itomProject with the externals: install next to the other third party libraries
    set(_x3pio_deps_default ${EXTERNAL_INSTALL_ROOT}/${EXTERNAL_PLATFORM_NAME}/xsd-${X3PIO_XSD_VERSION})
  else()
    set(_x3pio_deps_default ${CMAKE_BINARY_DIR}/3rdParty/xsd-${X3PIO_XSD_VERSION})
  endif()
  set(X3PIO_XSD_XERCES_DIR ${_x3pio_deps_default} CACHE PATH
    "Installation directory of Xerces-C++ and CodeSynthesis XSD built for x3pio.")

  set(_x3pio_prefix ${X3PIO_XSD_XERCES_DIR})
  if(WIN32)
    set(_x3pio_xsd_exe ${_x3pio_prefix}/bin/xsd.exe)
    set(_x3pio_xerces_lib ${_x3pio_prefix}/lib/xerces-c_3.lib)
    string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" _ ${X3PIO_XERCES_VERSION})
    set(_x3pio_xerces_bin ${_x3pio_prefix}/bin/xerces-c_${CMAKE_MATCH_1}_${CMAKE_MATCH_2}.dll)
    # Debug build of Xerces-C++ (debug postfix D)
    set(_x3pio_xerces_lib_debug ${_x3pio_prefix}/lib/xerces-c_3D.lib)
    set(_x3pio_xerces_bin_debug ${_x3pio_prefix}/bin/xerces-c_${CMAKE_MATCH_1}_${CMAKE_MATCH_2}D.dll)
  else()
    set(_x3pio_xsd_exe ${_x3pio_prefix}/bin/xsd)
    set(_x3pio_xerces_lib ${_x3pio_prefix}/lib/libxerces-c.a)
    set(_x3pio_xerces_bin "")
    set(_x3pio_xerces_lib_debug ${_x3pio_xerces_lib})
    set(_x3pio_xerces_bin_debug "")
  endif()
  set(_x3pio_files
    ${_x3pio_xsd_exe}
    ${_x3pio_xerces_lib}
    ${_x3pio_xerces_bin}
    ${_x3pio_xerces_lib_debug}
    ${_x3pio_xerces_bin_debug}
    ${_x3pio_prefix}/include/xercesc/util/XercesVersion.hpp
    ${_x3pio_prefix}/include/xsd/cxx/version.hxx)

  set(_x3pio_complete TRUE)
  foreach(_file ${_x3pio_files})
    if(NOT EXISTS ${_file})
      set(_x3pio_complete FALSE)
    endif()
  endforeach()

  if(NOT _x3pio_complete)
    message(STATUS "x3pio: building Xerces-C++ ${X3PIO_XERCES_VERSION} and XSD ${X3PIO_XSD_VERSION} "
      "(build2 ${X3PIO_BUILD2_VERSION}) into ${_x3pio_prefix}. This takes a while...")

    set(_x3pio_deps_bin ${CMAKE_CURRENT_BINARY_DIR}/dependencies)
    set(_x3pio_args
      -DX3PIO_DEPS_PREFIX:PATH=${_x3pio_prefix}
      -DX3PIO_XERCES_VERSION=${X3PIO_XERCES_VERSION}
      -DX3PIO_XSD_VERSION=${X3PIO_XSD_VERSION}
      -DX3PIO_BUILD2_VERSION=${X3PIO_BUILD2_VERSION}
      -DX3PIO_BUILD2_TOOLCHAIN_SHA256=${X3PIO_BUILD2_TOOLCHAIN_SHA256}
      -DX3PIO_BUILD2_BASEUTILS_SHA256=${X3PIO_BUILD2_BASEUTILS_SHA256}
      -DX3PIO_CPPGET_REPOSITORY=${X3PIO_CPPGET_REPOSITORY}
      -DX3PIO_CPPGET_FINGERPRINT=${X3PIO_CPPGET_FINGERPRINT}
      -DX3PIO_CXX_COMPILER:FILEPATH=${CMAKE_CXX_COMPILER})
    if(EXTERNAL_PARALLEL_JOBS)
      list(APPEND _x3pio_args -DX3PIO_DEPS_JOBS=${EXTERNAL_PARALLEL_JOBS})
    endif()

    # an existing build2 installation is used, otherwise build2 is bootstrapped
    find_program(X3PIO_BPKG_EXECUTABLE bpkg DOC "bpkg of an installed build2 toolchain (optional)")
    if(X3PIO_BPKG_EXECUTABLE)
      list(APPEND _x3pio_args -DX3PIO_BPKG_EXECUTABLE:FILEPATH=${X3PIO_BPKG_EXECUTABLE})
    endif()

    if(MSVC)
      # build2 is built with MSVC from a command prompt with the environment of
      # vcvarsall.bat of the Visual Studio installation of the C++ compiler
      if(NOT CMAKE_CXX_COMPILER MATCHES "^(.*)/Tools/MSVC/([0-9.]+)/bin/Host[^/]+/([^/]+)/cl\\.exe$")
        message(FATAL_ERROR "x3pio: cannot determine vcvarsall.bat from the compiler "
          "${CMAKE_CXX_COMPILER}. Install XSD and Xerces-C manually and set "
          "X3PIO_BUILD_XSD_XERCES to OFF.")
      endif()
      set(_x3pio_vcvarsall ${CMAKE_MATCH_1}/Auxiliary/Build/vcvarsall.bat)
      set(_x3pio_vcvars_ver ${CMAKE_MATCH_2})
      if(NOT CMAKE_MATCH_3 STREQUAL "x64")
        message(FATAL_ERROR "x3pio: XSD can only be built for x64 with MSVC (build2-baseutils "
          "are only available for x86_64). Install XSD and Xerces-C manually and set "
          "X3PIO_BUILD_XSD_XERCES to OFF.")
      endif()
      list(APPEND _x3pio_args
        -DX3PIO_VCVARSALL:FILEPATH=${_x3pio_vcvarsall}
        "-DX3PIO_VCVARS_ARGS=x64 -vcvars_ver=${_x3pio_vcvars_ver}")
    endif()

    set(_x3pio_generator -G ${CMAKE_GENERATOR})
    if(CMAKE_GENERATOR_PLATFORM)
      list(APPEND _x3pio_generator -A ${CMAKE_GENERATOR_PLATFORM})
    endif()
    if(CMAKE_GENERATOR_TOOLSET)
      list(APPEND _x3pio_generator -T ${CMAKE_GENERATOR_TOOLSET})
    endif()
    if(CMAKE_GENERATOR_INSTANCE)
      list(APPEND _x3pio_generator -DCMAKE_GENERATOR_INSTANCE:INTERNAL=${CMAKE_GENERATOR_INSTANCE})
    endif()
    if(CMAKE_MAKE_PROGRAM AND NOT CMAKE_GENERATOR MATCHES "Visual Studio")
      list(APPEND _x3pio_generator -DCMAKE_MAKE_PROGRAM:FILEPATH=${CMAKE_MAKE_PROGRAM})
    endif()

    execute_process(
      COMMAND ${CMAKE_COMMAND} ${_x3pio_generator} ${_x3pio_args}
              -S ${CMAKE_CURRENT_LIST_DIR} -B ${_x3pio_deps_bin}
      RESULT_VARIABLE _x3pio_result)
    if(_x3pio_result EQUAL 0)
      execute_process(
        COMMAND ${CMAKE_COMMAND} --build ${_x3pio_deps_bin} --config Release
        RESULT_VARIABLE _x3pio_result)
    endif()
    if(NOT _x3pio_result EQUAL 0)
      message(FATAL_ERROR "x3pio: building Xerces-C++ / XSD failed (see the output above, "
        "binary directory ${_x3pio_deps_bin}). Alternatively install XSD and Xerces-C "
        "manually and set X3PIO_BUILD_XSD_XERCES to OFF.")
    endif()
    foreach(_file ${_x3pio_files})
      if(NOT EXISTS ${_file})
        message(FATAL_ERROR "x3pio: ${_file} missing after the build of Xerces-C++ / XSD.")
      endif()
    endforeach()
  endif()

  # results for FindXerces.cmake and FindXsd.cmake (their find_* calls keep these values).
  # FindXerces.cmake removes XERCESC_LIBRARY and XERCESC_BINARY from the cache if
  # XERCESC_STATIC differs from XERCESC_WAS_STATIC (also if both are undefined).
  set(XERCESC_STATIC OFF)
  set(XERCESC_WAS_STATIC OFF CACHE INTERNAL "" FORCE)
  set(XSD_ROOT_DIR ${_x3pio_prefix} CACHE PATH "" FORCE)
  set(XSD_INCLUDE_DIR ${_x3pio_prefix}/include CACHE PATH "" FORCE)
  set(XSD_EXECUTABLE ${_x3pio_xsd_exe} CACHE FILEPATH "" FORCE)
  set(XERCESC_ROOT_DIR ${_x3pio_prefix} CACHE PATH "" FORCE)
  set(XERCESC_INCLUDE ${_x3pio_prefix}/include CACHE PATH "" FORCE)
  set(XERCESC_LIBRARY ${_x3pio_xerces_lib} CACHE FILEPATH "" FORCE)
  set(XERCESC_LIBRARY_DEBUG ${_x3pio_xerces_lib_debug} CACHE FILEPATH "" FORCE)
  set(XERCESC_BINARY ${_x3pio_xerces_bin} CACHE FILEPATH "" FORCE)
  # not set by FindXerces.cmake: debug runtime library of Xerces-C++, copied by x3pio
  set(XERCESC_BINARY_DEBUG ${_x3pio_xerces_bin_debug} CACHE FILEPATH
    "Debug binary file of Xerces-C (optional)" FORCE)
endif()
