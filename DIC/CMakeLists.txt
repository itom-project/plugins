###################################################################
###################################################################
#    CMake Template for a plugin of itom
#
#    You can use this template, use it in your plugins, modify it,
#    copy it and distribute it without any license restrictions.
###################################################################
###################################################################
cmake_minimum_required(VERSION 3.12...3.29)

set(target_name DIC) #->replace PCI6115 by the name of your plugin (one word)

project(${target_name})

# B-spline coefficient storage (arithmetic is always double). Benchmarks showed no speed difference,
# float storage only halves the memory of the coefficient image.
option(DIC_DOUBLE_PRECISION "Store the B-spline interpolation coefficients in double precision" ON)
if(DIC_DOUBLE_PRECISION)
    add_definitions(-DDIC_DOUBLE_PRECISION)
endif()

option(BUILD_TARGET64 "Build for 64 bit target if set to ON or 32 bit if set to OFF." ON)
set(ITOM_SDK_DIR NOTFOUND CACHE PATH "path of SDK subfolder of itom root (build) directory")

#this is to automatically detect the SDK subfolder of the itom build directory.
find_path(ITOM_SDK_DIR "cmake/itom_sdk.cmake"
    HINTS "C:/itom/build/itom/SDK"
          "${CMAKE_CURRENT_BINARY_DIR}/../../itom/SDK"
    DOC "path of SDK subfolder of itom root (build) directory")

if(NOT ITOM_SDK_DIR)
    message(FATAL_ERROR "ITOM_SDK_DIR is invalid. Provide itom SDK directory path first")
endif()


OPTION(USE_CUDA "Use CUDA computation capabilities if CUDA toolkit / drivers are found.")
set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR} ${ITOM_SDK_DIR}/cmake)

find_package(ITOM_SDK COMPONENTS dataobject itomCommonLib itomCommonQtLib itomWidgets REQUIRED)
find_package(OpenCV COMPONENTS core imgproc REQUIRED) #if you require openCV indicate all components that are required (e.g. core, imgproc...),
find_package(VisualLeakDetector QUIET) #silently detects the VisualLeakDetector for Windows (memory leak detector, optional)
find_package(Eigen REQUIRED)

include(ItomBuildMacros)
itom_init_cmake_policy(3.12)
itom_init_plugin_library(${target_name}) #Start the project, init compiler settings and set default configurations for plugins

itom_find_package_qt(ON Core LinguistTools Widgets)

# OpenMP: flags (release) and the definition USEOPENMP are set by itom_init_plugin_library (BUILD_OPENMP_ENABLE)

if(USE_CUDA)
    find_package(CUDA)
    if (CUDA_FOUND)
        enable_language(CUDA)
        ADD_DEFINITIONS(-DUSECUDA)
    else (CUDA_FOUND)
        SET(CUDA_FOUND FALSE)
        MESSAGE(STATUS "Have not found Cuda Toolkit, CUDA disabled")
    endif (CUDA_FOUND)
else(USE_CUDA)
    SET(CUDA_FOUND FALSE)
endif (USE_CUDA)


# HANDLE VERSION (FROM GIT)
UNSET(GIT_FOUND CACHE)
find_package(Git)
IF(BUILD_GIT_TAG AND GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} log -1 --format=%h/%cD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE GITVERSION
    RESULT_VARIABLE GITRESULT
    ERROR_VARIABLE GITERROR
    OUTPUT_STRIP_TRAILING_WHITESPACE)
#uncomment to enable output to cmake console
#message(STATUS "Git-Version: " ${GITVERSION} " Err: " ${GITRESULT} " RES: " ${GITERROR})
    CONFIGURE_FILE(${CMAKE_CURRENT_SOURCE_DIR}/gitVersion.h.in ${CMAKE_CURRENT_BINARY_DIR}/gitVersion.h @ONLY)
ENDIF (BUILD_GIT_TAG AND GIT_FOUND)
IF(NOT EXISTS ${CMAKE_CURRENT_BINARY_DIR}/gitVersion.h)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/gitVersion.h.in ${CMAKE_CURRENT_BINARY_DIR}/gitVersion.h @ONLY)
ENDIF (NOT EXISTS ${CMAKE_CURRENT_BINARY_DIR}/gitVersion.h)


IF(VISUALLEAKDETECTOR_FOUND AND VISUALLEAKDETECTOR_ENABLED)
    ADD_DEFINITIONS(-DVISUAL_LEAK_DETECTOR_CMAKE)
ENDIF(VISUALLEAKDETECTOR_FOUND AND VISUALLEAKDETECTOR_ENABLED)

INCLUDE_DIRECTORIES(
    ${QT_QTCORE_INCLUDE_DIR}
    ${EIGEN_INCLUDE_DIR}
    ${CMAKE_CURRENT_BINARY_DIR} #build directory of this plugin (recommended)
    ${CMAKE_CURRENT_SOURCE_DIR} #source directory of this plugin (recommended)
    ${OpenCV_DIR}/include       #include directory of OpenCV
    ${ITOM_SDK_INCLUDE_DIRS}    #include directory of the itom SDK (recommended)
    ${VISUALLEAKDETECTOR_INCLUDE_DIR} #include directory to the visual leak detector (recommended, does nothing if not available)
    #add further include directories here
)

LINK_DIRECTORIES(
    #add all linker directories
)

set(PLUGIN_HEADERS
    ${CMAKE_CURRENT_SOURCE_DIR}/dic.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dicPrivate.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dicInterpolation.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dicBSpline.h
	${CMAKE_CURRENT_BINARY_DIR}/pluginVersion.h
    ${CMAKE_CURRENT_BINARY_DIR}/gitVersion.h
    #add further header files (absolute paths e.g. using CMAKE_CURRENT_SOURCE_DIR)
)

set(PLUGIN_SOURCES
#    ${CMAKE_CURRENT_SOURCE_DIR}/dic.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicFilterDef.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicInterpolation.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicInterpolationItom.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicBSpline.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicInitialGuess.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicDisplacementSS.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicDisplacementFF.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicImageGeneration.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicDeformation.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/dicSpline.cpp
    #add further source files here
)


#Define Version in pluginVersion.h
configure_file( ${CMAKE_CURRENT_SOURCE_DIR}/pluginVersion.h.in ${CMAKE_CURRENT_BINARY_DIR}/pluginVersion.h)

if (CUDA_FOUND)
    list(APPEND PLUGIN_HEADERS ${CMAKE_CURRENT_SOURCE_DIR}/dicInterpolation.hu)
    list(APPEND PLUGIN_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/dicInterpolation.cu)
endif (CUDA_FOUND)

#Append rc file to the source files for adding information about the plugin
# to the properties of the DLL under Visual Studio.
if(MSVC)
    list(APPEND PLUGIN_SOURCES ${ITOM_SDK_INCLUDE_DIR}/../pluginLibraryVersion.rc)
endif(MSVC)

set(PLUGIN_UI
#    ${CMAKE_CURRENT_SOURCE_DIR}/dialogSpider8.ui
#    ${CMAKE_CURRENT_SOURCE_DIR}/dockSpider8.ui
)

set(PLUGIN_RCC
    #add absolute paths to any *.qrc resource files here
#    ${CMAKE_CURRENT_SOURCE_DIR}/resource.qrc
)


file (GLOB EXISTING_TRANSLATION_FILES "translation/*.ts")

# itom plugins are always shared libraries (BUILD_SHARED_LIBS is no longer defined by the itom project,
# the former LIBRARY_TYPE switch therefore produced a static library that itom cannot load)
add_library(${target_name} SHARED ${PLUGIN_SOURCES} ${PLUGIN_HEADERS} ${PLUGIN_UI} ${PLUGIN_RCC})

set_target_properties(${target_name} PROPERTIES AUTOMOC ON AUTORCC ON AUTOUIC ON)

target_link_libraries(${target_name} ${OpenCV_LIBS} ${ITOM_SDK_LIBRARIES} ${QT5_LIBRARIES} ${VISUALLEAKDETECTOR_LIBRARIES} ${QT_LIBRARIES})

set (FILES_TO_TRANSLATE ${PLUGIN_SOURCES} ${PLUGIN_HEADERS} ${PLUGIN_UI})
itom_library_translation(QM_FILES TARGET ${target_name} FILES_TO_TRANSLATE ${FILES_TO_TRANSLATE})

itom_configure_plugin_documentation(${target_name} DIC)

set(COPY_SOURCES "")
set(COPY_DESTINATIONS "")

itom_add_pluginlibrary_to_copy_list(${target_name} COPY_SOURCES COPY_DESTINATIONS)
itom_add_plugin_qm_files_to_copy_list(${target_name} QM_FILES COPY_SOURCES COPY_DESTINATIONS)

itom_post_build_copy_files(${target_name} COPY_SOURCES COPY_DESTINATIONS)
