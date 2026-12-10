# Superbuild of the third party dependencies of the x3pio plugin:
#
# * Xerces-C++ (XML parser, git tag v<version> of github.com/apache/xerces-c, CMake)
# * CodeSynthesis XSD (XML schema to C++ compiler 'xsd' and its header-only runtime
#   library libxsd). XSD is built with the build2 toolchain, which is bootstrapped from
#   its source package (on Windows together with the build2-baseutils package that
#   provides tar, curl, ... for build2). The XSD packages and their dependencies are
#   taken from the build2 package repository cppget.org.
#
# Everything is installed into X3PIO_DEPS_PREFIX (bin, include, lib), which has the
# layout of the former CodeSynthesis XSD binary distributions (Xerces-C and libxsd in the
# same include directory). The build2 toolchain itself is only needed during the build
# and stays in the binary directory of this project.
#
# This project is configured and built by x3pio_dependencies.cmake at configure time of
# the x3pio plugin, since FindXerces.cmake and FindXsd.cmake need the installed files.

cmake_minimum_required(VERSION 3.12...3.29)
project(x3pio_dependencies NONE)

include(ExternalProject)

foreach(_var X3PIO_DEPS_PREFIX X3PIO_XERCES_VERSION X3PIO_XSD_VERSION X3PIO_BUILD2_VERSION
        X3PIO_BUILD2_TOOLCHAIN_SHA256 X3PIO_CPPGET_REPOSITORY X3PIO_CPPGET_FINGERPRINT)
  if(NOT ${_var})
    message(FATAL_ERROR "${_var} is not set")
  endif()
endforeach()

if(NOT X3PIO_DEPS_JOBS)
  include(ProcessorCount)
  ProcessorCount(X3PIO_DEPS_JOBS)
  if(X3PIO_DEPS_JOBS EQUAL 0)
    set(X3PIO_DEPS_JOBS 1)
  endif()
endif()

set(_build2_url https://download.build2.org/${X3PIO_BUILD2_VERSION})
set(_build2_root ${CMAKE_BINARY_DIR}/build2)        # build2 installation (build-time only)
set(_xsd_config ${CMAKE_BINARY_DIR}/xsd-config)     # bpkg configuration of XSD
set(_scripts ${CMAKE_BINARY_DIR}/scripts)

#
# Xerces-C++
#
# Windows: shared library (xerces-c_3_3.dll, copied to the lib folder of itom by x3pio).
# Other platforms: static library with position independent code, linked into the
# shared library iso5436-2-xml of x3pio (no additional runtime library path required).
#
if(WIN32)
  set(_xerces_shared ON)
else()
  set(_xerces_shared OFF)
endif()

ExternalProject_Add(xerces-c
  GIT_REPOSITORY https://github.com/apache/xerces-c.git
  GIT_TAG v${X3PIO_XERCES_VERSION}
  GIT_SHALLOW TRUE
  GIT_CONFIG core.longpaths=true
  UPDATE_DISCONNECTED TRUE
  CMAKE_ARGS
    -DCMAKE_INSTALL_PREFIX:PATH=${X3PIO_DEPS_PREFIX}
    -DCMAKE_INSTALL_LIBDIR:PATH=lib
    -DCMAKE_BUILD_TYPE:STRING=Release
    -DCMAKE_POSITION_INDEPENDENT_CODE:BOOL=ON
    -DBUILD_SHARED_LIBS:BOOL=${_xerces_shared}
    -Dnetwork:BOOL=OFF
    -DCMAKE_POLICY_VERSION_MINIMUM:STRING=3.5
  BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --config Release --parallel ${X3PIO_DEPS_JOBS}
  INSTALL_COMMAND ${CMAKE_COMMAND} --install <BINARY_DIR> --config Release
)

if(WIN32)
  # MSVC: additional Debug build (xerces-c_3D.lib, xerces-c_<major>_<minor>D.dll), such that
  # the Debug build of x3pio uses the same C runtime as Xerces-C++. It is installed before
  # the Release build, so the installed sample programs are the Release versions.
  ExternalProject_Add_Step(xerces-c build_debug
    COMMENT "Building and installing the Debug configuration of Xerces-C++"
    COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --config Debug --parallel ${X3PIO_DEPS_JOBS}
    COMMAND ${CMAKE_COMMAND} --install <BINARY_DIR> --config Debug
    DEPENDEES build
    DEPENDERS install
  )
endif()

#
# build2 toolchain
#
if(X3PIO_BPKG_EXECUTABLE)
  # existing build2 installation
  get_filename_component(_build2_bin "${X3PIO_BPKG_EXECUTABLE}" DIRECTORY)
  add_custom_target(build2)
  add_dependencies(build2 xerces-c)
else()
  set(_build2_bin ${_build2_root}/bin)
  set(_build2_src ${CMAKE_BINARY_DIR}/build2-toolchain)
  file(MAKE_DIRECTORY ${_scripts})

  if(WIN32)
    if(NOT X3PIO_BUILD2_BASEUTILS_SHA256 OR NOT X3PIO_VCVARSALL)
      message(FATAL_ERROR "X3PIO_BUILD2_BASEUTILS_SHA256 and X3PIO_VCVARSALL are required on Windows")
    endif()
    # The base utilities are extracted to the installation directory of build2 (as
    # described in BOOTSTRAP-WINDOWS of the build2 toolchain).
    ExternalProject_Add(build2-baseutils
      URL ${_build2_url}/build2-baseutils-${X3PIO_BUILD2_VERSION}-x86_64-windows.zip
      URL_HASH SHA256=${X3PIO_BUILD2_BASEUTILS_SHA256}
      DOWNLOAD_EXTRACT_TIMESTAMP ON
      SOURCE_DIR ${_build2_root}
      CONFIGURE_COMMAND ""
      BUILD_COMMAND ""
      INSTALL_COMMAND ""
    )
    file(TO_NATIVE_PATH "${_build2_root}" _build2_root_native)
    file(TO_NATIVE_PATH "${_build2_src}" _build2_src_native)
    file(TO_NATIVE_PATH "${X3PIO_VCVARSALL}" _vcvarsall_native)
    file(WRITE ${_scripts}/build2.bat
      "@echo off\r\n"
      "rem the bootstrap can only run once in a source tree: skip it if build2 is installed\r\n"
      "if exist \"${_build2_root_native}\\bin\\bpkg.exe\" exit /b 0\r\n"
      "rem build-msvc.bat calls batch files of the current directory\r\n"
      "set \"NoDefaultCurrentDirectoryInExePath=\"\r\n"
      "call \"${_vcvarsall_native}\" ${X3PIO_VCVARS_ARGS} >nul\r\n"
      "if errorlevel 1 exit /b 1\r\n"
      "set \"PATH=${_build2_root_native}\\bin;%PATH%\"\r\n"
      "cd /d \"${_build2_src_native}\"\r\n"
      "if errorlevel 1 exit /b 1\r\n"
      "call .\\build-msvc.bat --local --no-bdep --install-dir \"${_build2_root_native}\" -j ${X3PIO_DEPS_JOBS} cl\r\n"
      "if errorlevel 1 exit /b 1\r\n")
    set(_build2_command cmd /c ${_scripts}/build2.bat)
    set(_build2_depends build2-baseutils)
  else()
    if(NOT X3PIO_CXX_COMPILER)
      message(FATAL_ERROR "X3PIO_CXX_COMPILER is required")
    endif()
    file(WRITE ${_scripts}/build2.sh
      "#!/bin/sh\n"
      "set -e\n"
      "# the bootstrap can only run once in a source tree: skip it if build2 is installed\n"
      "if [ -x \"${_build2_root}/bin/bpkg\" ]; then exit 0; fi\n"
      "cd \"${_build2_src}\"\n"
      "./build.sh --local --no-bdep --install-dir \"${_build2_root}\" --sudo false -j ${X3PIO_DEPS_JOBS} \"${X3PIO_CXX_COMPILER}\"\n")
    set(_build2_command sh ${_scripts}/build2.sh)
    set(_build2_depends)
  endif()
  # The projects are built one after another (each of them already uses all cores):
  # concurrent builds of the bootstrap and of Xerces-C++ led to sporadic failures of the
  # compiler checks of Xerces-C++ (MSVC: C1090 PDB API call failed).
  list(APPEND _build2_depends xerces-c)

  # Note: if the bootstrap fails, the toolchain source must be extracted afresh, i.e.
  # delete the directory build2-toolchain and the stamp files of build2 in the binary
  # directory of this project.
  ExternalProject_Add(build2
    URL ${_build2_url}/build2-toolchain-${X3PIO_BUILD2_VERSION}.tar.xz
    URL_HASH SHA256=${X3PIO_BUILD2_TOOLCHAIN_SHA256}
    DOWNLOAD_EXTRACT_TIMESTAMP ON
    SOURCE_DIR ${_build2_src}
    BUILD_IN_SOURCE TRUE
    CONFIGURE_COMMAND ""
    BUILD_COMMAND ${_build2_command}
    INSTALL_COMMAND ""
    DEPENDS ${_build2_depends}
  )
endif()

#
# CodeSynthesis XSD (compiler xsd and runtime library libxsd)
#
# The XSD compiler is linked statically (config.bin.lib=static), such that it does not
# need the shared libraries of its dependencies (libcutl, libxsd-frontend and the build2
# package of Xerces-C++). Only the files of the packages xsd and libxsd are installed
# (config.install.scope=project).
#
file(MAKE_DIRECTORY ${_scripts})
set(_bpkg_packages "xsd/${X3PIO_XSD_VERSION} libxsd/${X3PIO_XSD_VERSION}")
if(WIN32)
  file(TO_NATIVE_PATH "${_build2_bin}" _build2_bin_native)
  file(TO_NATIVE_PATH "${_xsd_config}" _xsd_config_native)
  file(TO_NATIVE_PATH "${X3PIO_DEPS_PREFIX}" _prefix_native)
  file(TO_NATIVE_PATH "${X3PIO_VCVARSALL}" _vcvarsall_native)
  file(WRITE ${_scripts}/xsd.bat
    "@echo off\r\n"
    "rem build-msvc.bat calls batch files of the current directory\r\n"
    "set \"NoDefaultCurrentDirectoryInExePath=\"\r\n"
    "call \"${_vcvarsall_native}\" ${X3PIO_VCVARS_ARGS} >nul\r\n"
    "if errorlevel 1 exit /b 1\r\n"
    "set \"PATH=${_build2_bin_native};%PATH%\"\r\n"
    "if exist \"${_xsd_config_native}\" rmdir /s /q \"${_xsd_config_native}\"\r\n"
    "bpkg create -d \"${_xsd_config_native}\" cc config.cxx=cl config.cc.coptions=/O2 config.bin.lib=static \"config.install.root=${_prefix_native}\"\r\n"
    "if errorlevel 1 exit /b 1\r\n"
    "bpkg add -d \"${_xsd_config_native}\" ${X3PIO_CPPGET_REPOSITORY}\r\n"
    "if errorlevel 1 exit /b 1\r\n"
    "bpkg fetch -d \"${_xsd_config_native}\" --trust ${X3PIO_CPPGET_FINGERPRINT}\r\n"
    "if errorlevel 1 exit /b 1\r\n"
    "bpkg build -d \"${_xsd_config_native}\" --yes ${_bpkg_packages}\r\n"
    "if errorlevel 1 exit /b 1\r\n"
    "bpkg install -d \"${_xsd_config_native}\" !config.install.scope=project xsd libxsd\r\n"
    "if errorlevel 1 exit /b 1\r\n")
  set(_xsd_command cmd /c ${_scripts}/xsd.bat)
else()
  file(WRITE ${_scripts}/xsd.sh
    "#!/bin/sh\n"
    "set -e\n"
    "PATH=\"${_build2_bin}:$PATH\"\n"
    "export PATH\n"
    "rm -rf \"${_xsd_config}\"\n"
    "bpkg create -d \"${_xsd_config}\" cc \"config.cxx=${X3PIO_CXX_COMPILER}\" config.cc.coptions=-O2 config.bin.lib=static \"config.install.root=${X3PIO_DEPS_PREFIX}\"\n"
    "bpkg add -d \"${_xsd_config}\" ${X3PIO_CPPGET_REPOSITORY}\n"
    "bpkg fetch -d \"${_xsd_config}\" --trust ${X3PIO_CPPGET_FINGERPRINT}\n"
    "bpkg build -d \"${_xsd_config}\" --yes ${_bpkg_packages}\n"
    "bpkg install -d \"${_xsd_config}\" !config.install.scope=project xsd libxsd\n")
  set(_xsd_command sh ${_scripts}/xsd.sh)
endif()

ExternalProject_Add(xsd
  DOWNLOAD_COMMAND ""
  SOURCE_DIR ${_xsd_config}
  CONFIGURE_COMMAND ""
  BUILD_COMMAND ${_xsd_command}
  INSTALL_COMMAND ""
  DEPENDS build2
)
