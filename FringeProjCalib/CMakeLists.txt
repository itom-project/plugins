cmake_minimum_required(VERSION 3.12...3.29)

set(target_name FringeProjCalib)

project(${target_name})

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

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR} ${ITOM_SDK_DIR}/cmake)

find_package(ITOM_SDK COMPONENTS dataobject itomCommonLib itomCommonQtLib REQUIRED)
find_package(OpenCV COMPONENTS core imgproc REQUIRED)

#The functions of calib3d (OpenCV 3.x, 4.x) are in the modules geometry (5.1+) or 3d (5.0) in OpenCV 5.
#The header opencv2/calib3d.hpp of OpenCV 5 also includes the modules calib and stereo.
#Only modules that exist in the found OpenCV are requested.
if(OpenCV_VERSION VERSION_LESS "5.0")
    set(OPENCV_CALIB_MODULES calib3d)
else()
    set(OPENCV_CALIB_MODULES)
    foreach(module geometry 3d calib stereo)
        if(";${OpenCV_LIB_COMPONENTS};" MATCHES ";opencv_${module};")
            list(APPEND OPENCV_CALIB_MODULES ${module})
        endif()
    endforeach()
endif()
find_package(OpenCV COMPONENTS core imgproc ${OPENCV_CALIB_MODULES} REQUIRED)

include(ItomBuildMacros)
itom_init_cmake_policy(3.12)
#Start the project, init compiler settings and set default configurations for plugins.
#This also finds the VisualLeakDetector, creates gitVersion.h and sets the OpenMP flags and USEOPENMP.
itom_init_plugin_library(${target_name})

itom_find_package_qt(ON Core LinguistTools Widgets)

include_directories(
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${ITOM_SDK_INCLUDE_DIRS}
    ${VISUALLEAKDETECTOR_INCLUDE_DIR}
)

#Define version in pluginVersion.h. The version of the itom plugins is only known if this
#plugin is built together with the others, there is no upper limit for itom otherwise.
if(NOT DEFINED itom_plugins_VERSION_MAJOR)
    set(itom_plugins_VERSION_MAJOR 255)
    set(itom_plugins_VERSION_MINOR 0)
    set(itom_plugins_VERSION_PATCH 0)
endif()
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/pluginVersion.h.in ${CMAKE_CURRENT_BINARY_DIR}/pluginVersion.h)

set(PLUGIN_HEADERS
    ${CMAKE_CURRENT_SOURCE_DIR}/FringeProjCalib.h
    ${CMAKE_CURRENT_SOURCE_DIR}/jointCalib.h
    ${CMAKE_CURRENT_SOURCE_DIR}/gridDetection.h
    ${CMAKE_CURRENT_SOURCE_DIR}/rectifiedSearch.h
    ${CMAKE_CURRENT_BINARY_DIR}/pluginVersion.h
    ${CMAKE_CURRENT_BINARY_DIR}/gitVersion.h
)

set(PLUGIN_UI
)

set(PLUGIN_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/FringeProjCalib.cpp
)

set(PLUGIN_RCC
    #add absolute paths to any *.qrc resource files here
)

#Add version information to the plugIn-dll under MSVC
if(MSVC)
    list(APPEND PLUGIN_SOURCES ${ITOM_SDK_INCLUDE_DIR}/../pluginLibraryVersion.rc)
endif(MSVC)


add_library(${target_name} SHARED ${PLUGIN_SOURCES} ${PLUGIN_HEADERS} ${PLUGIN_UI} ${PLUGIN_RCC})

# Qt: enable all automoc, autouic and autorcc.
set_target_properties(${target_name} PROPERTIES AUTOMOC ON AUTORCC ON AUTOUIC ON)

target_link_libraries(${target_name} ${QT_LIBRARIES} ${OpenCV_LIBS} ${ITOM_SDK_LIBRARIES} ${QT5_LIBRARIES} ${VISUALLEAKDETECTOR_LIBRARIES})


set(FILES_TO_TRANSLATE ${PLUGIN_SOURCES} ${PLUGIN_HEADERS} ${PLUGIN_UI})
itom_library_translation(QM_FILES TARGET ${target_name} FILES_TO_TRANSLATE ${FILES_TO_TRANSLATE})

itom_configure_plugin_documentation(${target_name} fringeProjCalib)

# COPY SECTION
set(COPY_SOURCES "")
set(COPY_DESTINATIONS "")
itom_add_pluginlibrary_to_copy_list(${target_name} COPY_SOURCES COPY_DESTINATIONS)
itom_add_plugin_qm_files_to_copy_list(${target_name} QM_FILES COPY_SOURCES COPY_DESTINATIONS)
itom_post_build_copy_files(${target_name} COPY_SOURCES COPY_DESTINATIONS)
