# Copyright (c) 2026 Eric J. Goossen
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# tests/CMakeLists.txt
#
# GoogleTest is fetched from source (mirroring how the root CMakeLists.txt
# pulls in yaml-cpp) rather than found via find_package(GTest). Ubuntu's
# libgtest-dev package only ships headers/source, not prebuilt libraries,
# so find_package(GTest) fails on a stock CI runner -- fetching source
# avoids depending on the distro package at all.
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
    GIT_SHALLOW TRUE
)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
include(GoogleTest)

# One executable per top-level tests/*.cpp file, named after its stem --
# tests/domain_math_matrix.cpp becomes the `domain_math_matrix` target.
# CONFIGURE_DEPENDS (same as the root CMakeLists.txt's own source glob)
# makes CMake re-scan this directory on the next build after a file is
# added or removed, so a new test file needs no CMakeLists.txt edit.
# Non-recursive: tests/support/ holds shared headers only, never its own
# test executables.
file(GLOB ACHILLES_TEST_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp"
)

foreach(_test_src ${ACHILLES_TEST_SOURCES})
    get_filename_component(target ${_test_src} NAME_WE)
    # The display's own tests (display_*.cpp), and the shared example helper
    # that builds a display controller (examples_flying_camera.cpp), need the
    # display built.
    if (target MATCHES "^(display_|examples_flying_camera$)"
        AND NOT ACHILLES_WITH_DISPLAY)
        continue()
    endif ()
    # The OpenGL wrappers' own tests (util_gl_gl, _mesh, _shader) need the
    # GPU built: without it those wrappers aren't compiled at all.
    if (target MATCHES "^util_gl_(gl|mesh|shader)$" AND NOT ACHILLES_WITH_GPU)
        continue()
    endif ()

    add_executable(${target} ${_test_src})
    if (target MATCHES "^(display_|examples_flying_camera$)")
        target_link_libraries(${target} PRIVATE achilles_display)
    endif ()
    target_include_directories(${target}
        PRIVATE
            ${PROJECT_SOURCE_DIR}/src
            ${PROJECT_SOURCE_DIR}/include
    )
    target_link_libraries(${target}
        PRIVATE
            gtest
            gtest_main
            achilles_lib
    )
    # Lets a test load the real files under examples/ (examples_*.cpp)
    # rather than a copy of them.
    target_compile_definitions(${target}
        PRIVATE ACHILLES_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    )

    gtest_discover_tests(${target})
endforeach()

# Emulated batches give util_simd_ops the 4-, 8- and 32-lane widths
# testing.md 9.4 asks for, whatever the build's native SIMD target; xsimd
# reads the switch before it is first included.
target_compile_definitions(util_simd_ops PRIVATE XSIMD_WITH_EMULATED=1)

# tests/consumer, configured, built and run as its own project -- Achilles
# included the way another repo includes it -- once without the GPU and,
# when this build has it, once with. Same generator and compilers as this build; the nested build
# reuses the dependency sources this one already fetched rather than
# fetching them again. Each keeps its own build directory, so a rerun is
# incremental.
set(_consumer_options
    -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}
    -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
)
if (CMAKE_CXX_COMPILER_LAUNCHER)
    list(APPEND _consumer_options
        -DCMAKE_C_COMPILER_LAUNCHER=${CMAKE_C_COMPILER_LAUNCHER}
        -DCMAKE_CXX_COMPILER_LAUNCHER=${CMAKE_CXX_COMPILER_LAUNCHER}
    )
endif ()
foreach (_dep yaml-cpp xsimd)
    string(TOUPPER ${_dep} _dep_upper)
    if (${_dep}_SOURCE_DIR)
        list(APPEND _consumer_options
            -DFETCHCONTENT_SOURCE_DIR_${_dep_upper}=${${_dep}_SOURCE_DIR}
        )
    endif ()
endforeach ()

set(_consumer_variants no_gpu OFF)
if (ACHILLES_WITH_GPU)
    list(APPEND _consumer_variants gpu ON)
endif ()
while (_consumer_variants)
    list(POP_FRONT _consumer_variants _name _gpu)
    set(_dir ${CMAKE_CURRENT_BINARY_DIR}/consumer_${_name})
    add_test(NAME consumer_${_name}
        COMMAND ${CMAKE_CTEST_COMMAND}
            --build-and-test
                ${CMAKE_CURRENT_SOURCE_DIR}/consumer
                ${_dir}
            --build-generator ${CMAKE_GENERATOR}
            --build-makeprogram ${CMAKE_MAKE_PROGRAM}
            --build-config $<CONFIG>
            --build-options ${_consumer_options} -DACHILLES_WITH_GPU=${_gpu}
            --test-command ${_dir}/consumer
    )
    # Run alone: each is a whole nested build, at the build tool's own
    # parallelism, so two at once (or beside other tests, under ctest -j)
    # can run a small machine out of memory.
    set_tests_properties(consumer_${_name} PROPERTIES
        LABELS consumer
        TIMEOUT 900
        RUN_SERIAL TRUE
    )
endwhile ()

# Each example program, run: headless for one simulated second, on its own
# scene -- so a program that no longer loads its scene, or fails a step,
# fails here. The viewer runs each scene with every window it opens (or
# none, where no screen can be started) for half a simulated second.
set(_example_scenes
    two_joint_arm two_joint_arm
    dominoes dominoes
    waypoint_robot waypoint_robot
    ball_balance ball_balance
    maze maze
    pan_tilt pan_tilt
    # Scenes with no program of their own: what the viewer is for.
    none three_joint_arm
    none asymmetric_two_joint_arm
)
while (_example_scenes)
    list(POP_FRONT _example_scenes _program _scene)
    set(_dir ${PROJECT_SOURCE_DIR}/examples/${_scene})
    if (TARGET ${_program} AND NOT _program STREQUAL "pan_tilt")
        add_test(NAME example_${_program}_runs
            COMMAND ${_program} ${_dir}/${_scene}.arow ${_dir}/sim_config.yaml
                --headless --seconds 1
        )
        set_tests_properties(example_${_program}_runs PROPERTIES
            LABELS examples TIMEOUT 300
        )
        if (_program STREQUAL "maze")
            # The maze program fails a run that ends with the robot still
            # inside, which one second always does: what's checked here is
            # that it ran its second, reporting at its end.
            set_tests_properties(example_maze_runs PROPERTIES
                PASS_REGULAR_EXPRESSION "t= +1\\.00s"
            )
        endif ()
    endif ()
    if (TARGET viewer)
        add_test(NAME viewer_shows_${_scene}
            COMMAND viewer ${_dir}/${_scene}.arow ${_dir}/sim_config.yaml
                --seconds 0.5
        )
        set_tests_properties(viewer_shows_${_scene} PROPERTIES
            LABELS examples TIMEOUT 300
        )
    endif ()
endwhile ()
if (TARGET viewer)
    # A bad command line says so and fails, rather than running anything.
    add_test(NAME viewer_rejects_a_bad_command_line
        COMMAND viewer ${PROJECT_SOURCE_DIR}/examples/maze/maze.arow
            --integrator nonsense
    )
    set_tests_properties(viewer_rejects_a_bad_command_line PROPERTIES
        WILL_FAIL TRUE LABELS examples
    )
endif ()
