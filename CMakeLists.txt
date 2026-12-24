cmake_minimum_required(VERSION 3.20)
project(CamDesignerQt LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(Qt6 REQUIRED COMPONENTS Core Concurrent Gui Widgets)

find_path(MATIO_INCLUDE_DIR NAMES matio.h)
find_library(MATIO_LIBRARY NAMES matio)

set(CAM_CORE_SOURCES
    core/types.cpp
    core/curve.cpp
    core/kinematics_cam.cpp
    core/geometry_checks.cpp
    core/forward_scoring.cpp
    core/ai_optimizer.cpp
    core/route_refinement.cpp
    core/route_descent.cpp
    core/reverse_export.cpp
    core/route_editing.cpp
    core/cam_package.cpp
    core/project_io.cpp
    core/app_controller.cpp
)

add_library(cam_core STATIC ${CAM_CORE_SOURCES})
target_include_directories(cam_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(cam_core PUBLIC Threads::Threads Qt6::Core OpenSSL::Crypto PRIVATE Qt6::Concurrent)

if(MSVC)
    target_compile_options(cam_core PRIVATE /W4 /utf-8)
else()
    target_compile_options(cam_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(MATIO_INCLUDE_DIR AND MATIO_LIBRARY)
    target_compile_definitions(cam_core PUBLIC CAM_HAS_MATIO=1)
    target_include_directories(cam_core PRIVATE ${MATIO_INCLUDE_DIR})
    target_link_libraries(cam_core PUBLIC ${MATIO_LIBRARY})
    message(STATUS "MATIO enabled: ${MATIO_LIBRARY}")
else()
    target_compile_definitions(cam_core PUBLIC CAM_HAS_MATIO=0)
    message(STATUS "MATIO not found; .mat I/O disabled")
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(cam_native_tests tests/test_native_numerics.cpp)
    target_link_libraries(cam_native_tests PRIVATE cam_core)
    add_test(NAME native_numerics COMMAND cam_native_tests)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/gui/main.cpp")
    # Invoke Qt moc via relative ASCII paths from source dir to avoid MSYS2/Windows
    # ANSI-codepage failures when workspace ancestor directories contain non-ASCII chars.
    set(_moc_include_dirs
        ${Qt6Core_INCLUDE_DIRS}
        ${Qt6Gui_INCLUDE_DIRS}
        ${Qt6Widgets_INCLUDE_DIRS}
    )
    list(REMOVE_DUPLICATES _moc_include_dirs)
    set(_moc_flags "-I.")
    foreach(_inc IN LISTS _moc_include_dirs)
        list(APPEND _moc_flags "-I${_inc}")
    endforeach()

    file(RELATIVE_PATH _rel_bin "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}")
    set(_moc_outputs)
    foreach(_hdr IN ITEMS gui/track_canvas.h gui/steer_plot_widget.h gui/cam_profile_widget.h gui/main_window.h)
        get_filename_component(_stem "${_hdr}" NAME_WE)
        set(_out_abs "${CMAKE_CURRENT_BINARY_DIR}/moc_${_stem}.cpp")
        set(_out_rel "${_rel_bin}/moc_${_stem}.cpp")
        add_custom_command(
            OUTPUT "${_out_abs}"
            COMMAND "$<TARGET_FILE:Qt6::moc>" ${_moc_flags} -o "${_out_rel}" "${_hdr}"
            DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${_hdr}"
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
            COMMENT "Running Qt moc on ${_hdr}"
            VERBATIM
        )
        list(APPEND _moc_outputs "${_out_abs}")
    endforeach()

    find_package(jsoncpp CONFIG REQUIRED)
    add_library(cam_widgets STATIC
        gui/camx_io.cpp
        gui/track_canvas.cpp
        gui/steer_plot_widget.cpp
        gui/cam_profile_widget.cpp
        gui/main_window.cpp
        ${_moc_outputs}
    )
    target_link_libraries(cam_widgets PUBLIC cam_core Qt6::Core Qt6::Gui Qt6::Widgets PRIVATE JsonCpp::JsonCpp)
    add_executable(cam_designer WIN32 gui/main.cpp)
    target_link_libraries(cam_designer PRIVATE cam_widgets)
    if(MSVC)
        target_compile_options(cam_widgets PRIVATE /W4 /utf-8)
        target_compile_options(cam_designer PRIVATE /W4 /utf-8)
    else()
        target_compile_options(cam_widgets PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(cam_designer PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    if(BUILD_TESTING)
        add_executable(cam_reset_tests tests/test_reset_calculation.cpp)
        target_link_libraries(cam_reset_tests PRIVATE cam_widgets)
        add_test(NAME reset_calculation COMMAND cam_reset_tests -platform offscreen)
        set_tests_properties(reset_calculation PROPERTIES TIMEOUT 45)

        if(MATIO_INCLUDE_DIR AND MATIO_LIBRARY)
            add_executable(cam_format_tests tests/test_project_formats.cpp)
            target_include_directories(cam_format_tests PRIVATE ${MATIO_INCLUDE_DIR})
            target_link_libraries(cam_format_tests PRIVATE cam_widgets)
            if(MSVC)
                target_compile_options(cam_format_tests PRIVATE /utf-8)
            endif()
            add_test(NAME project_formats COMMAND cam_format_tests)
        endif()
    endif()
endif()
