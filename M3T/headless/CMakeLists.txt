cmake_minimum_required(VERSION 3.16)
project(m3t_headless LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(M3T_BUILD_HEADLESS "Build minimal headless region-tracking shared library" ON)
option(M3T_BUILD_CACHEGEN "Build offline model cache generator CLI" OFF)
set(M3T_EIGEN3_INCLUDE_DIR "" CACHE PATH "Optional explicit Eigen3 include directory")

get_filename_component(M3T_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

if (M3T_EIGEN3_INCLUDE_DIR)
    set(M3T_EIGEN_INCLUDES "${M3T_EIGEN3_INCLUDE_DIR}")
else ()
    find_package(Eigen3 3.3.2 REQUIRED)
    set(M3T_EIGEN_INCLUDES "")
endif ()

if (M3T_BUILD_HEADLESS)
    set(HEADLESS_CORE_SOURCES
        "${M3T_ROOT}/src/common.cpp"
        "${M3T_ROOT}/src/body.cpp"
        "${M3T_ROOT}/src/model.cpp"
        "${M3T_ROOT}/src/region_model.cpp"
        "${M3T_ROOT}/src/camera.cpp"
        "${M3T_ROOT}/src/color_histograms.cpp"
        "${M3T_ROOT}/src/modality.cpp"
        "${M3T_ROOT}/src/region_modality.cpp"
        "${M3T_ROOT}/src/link.cpp"
        "${M3T_ROOT}/src/constraint.cpp"
        "${M3T_ROOT}/src/soft_constraint.cpp"
        "${M3T_ROOT}/src/optimizer.cpp"
        "${M3T_ROOT}/src/refiner.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/shim/renderer_stubs.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/headless_c_api.cpp"
    )

    add_library(m3t_headless SHARED ${HEADLESS_CORE_SOURCES})
    set_target_properties(m3t_headless PROPERTIES
        OUTPUT_NAME "m3t"
        MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>"
    )
    target_include_directories(m3t_headless
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}/include"
        PRIVATE
            "${CMAKE_CURRENT_SOURCE_DIR}/shim"
            "${M3T_ROOT}/include"
            "${M3T_ROOT}/third_party"
            ${M3T_EIGEN_INCLUDES}
    )
    if (NOT M3T_EIGEN3_INCLUDE_DIR)
        target_link_libraries(m3t_headless PRIVATE Eigen3::Eigen)
    endif ()

    # Enforce MPL-2.0-only Eigen modules (forbids LGPL Eigen components).
    target_compile_definitions(m3t_headless PRIVATE
        M3T_HEADLESS_BUILDING
        EIGEN_MPL2_ONLY
        NOMINMAX
        _USE_MATH_DEFINES
    )

    if (MSVC)
        target_compile_options(m3t_headless PRIVATE /O2 /GL /W1 /wd4068 /wd4244 /wd4267 /wd4305 /wd4996)
        target_link_options(m3t_headless PRIVATE /LTCG /OPT:REF /OPT:ICF)
    else ()
        target_compile_options(m3t_headless PRIVATE
            -O3 -flto -fvisibility=hidden -fvisibility-inlines-hidden
            -ffunction-sections -fdata-sections -Wno-unknown-pragmas
        )
        target_link_options(m3t_headless PRIVATE -flto -Wl,--gc-sections -Wl,--exclude-libs,ALL)
    endif ()
endif ()

if (M3T_BUILD_CACHEGEN)
    find_package(OpenMP REQUIRED)
    find_package(GLEW REQUIRED)
    if (UNIX)
        set(OpenGL_GL_PREFERENCE LEGACY)
    endif ()
    find_package(OpenGL REQUIRED)
    set(M3T_GLFW3_INCLUDE_DIR "" CACHE PATH "Optional explicit GLFW3 include directory")
    set(M3T_GLFW3_LIBRARY "" CACHE FILEPATH "Optional explicit GLFW3 library path")
    if (M3T_GLFW3_INCLUDE_DIR AND M3T_GLFW3_LIBRARY)
        set(M3T_GLFW_TARGET "${M3T_GLFW3_LIBRARY}")
        set(M3T_GLFW_INCLUDES "${M3T_GLFW3_INCLUDE_DIR}")
    else ()
        find_package(glfw3 3.1.2 REQUIRED)
        set(M3T_GLFW_TARGET glfw)
        set(M3T_GLFW_INCLUDES "")
    endif ()
    find_package(OpenCV 4.3.0 REQUIRED COMPONENTS core imgproc imgcodecs)

    set(CACHEGEN_SOURCES
        "${M3T_ROOT}/src/common.cpp"
        "${M3T_ROOT}/src/body.cpp"
        "${M3T_ROOT}/src/renderer_geometry.cpp"
        "${M3T_ROOT}/src/renderer.cpp"
        "${M3T_ROOT}/src/normal_renderer.cpp"
        "${M3T_ROOT}/src/silhouette_renderer.cpp"
        "${M3T_ROOT}/src/model.cpp"
        "${M3T_ROOT}/src/region_model.cpp"
        "${M3T_ROOT}/src/depth_model.cpp"
        "${M3T_ROOT}/src/camera.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/m3t_cachegen.cpp"
    )

    add_executable(m3t_cachegen ${CACHEGEN_SOURCES})
    target_include_directories(m3t_cachegen PRIVATE
        "${M3T_ROOT}/include"
        "${M3T_ROOT}/third_party"
        ${M3T_EIGEN_INCLUDES}
        ${M3T_GLFW_INCLUDES}
        ${OpenCV_INCLUDE_DIRS}
    )
    target_compile_definitions(m3t_cachegen PRIVATE EIGEN_MPL2_ONLY NOMINMAX _USE_MATH_DEFINES)
    if (NOT M3T_EIGEN3_INCLUDE_DIR)
        target_link_libraries(m3t_cachegen PRIVATE Eigen3::Eigen)
    endif ()
    target_link_libraries(m3t_cachegen PRIVATE
        OpenGL::GL
        GLEW::GLEW
        ${M3T_GLFW_TARGET}
        ${OpenCV_LIBS}
        OpenMP::OpenMP_CXX
    )
    if (MSVC)
        target_compile_options(m3t_cachegen PRIVATE /O2 /openmp:experimental /W1 /wd4244 /wd4267 /wd4305 /wd4996)
    else ()
        target_compile_options(m3t_cachegen PRIVATE -O3)
    endif ()
endif ()
