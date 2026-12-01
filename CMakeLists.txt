cmake_minimum_required(VERSION 3.16)
project(HandEyeCalibration VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

set(OPENCV "" CACHE PATH "Legacy OpenCV 4.10 build directory")
set(EIGEN "" CACHE PATH "Legacy Eigen headers directory")
set(CERES "" CACHE PATH "Legacy Ceres installation directory")

if(OPENCV OR EIGEN OR CERES)
    foreach(dependency IN ITEMS OPENCV EIGEN CERES)
        if(NOT IS_DIRECTORY "${${dependency}}")
            message(FATAL_ERROR "Set ${dependency} to the corresponding legacy dependency directory.")
        endif()
    endforeach()
    add_library(handeye_opencv INTERFACE)
    target_include_directories(handeye_opencv INTERFACE "${OPENCV}/include")
    target_link_libraries(handeye_opencv INTERFACE
        debug "${OPENCV}/x64/vc16/lib/opencv_world4100d.lib"
        optimized "${OPENCV}/x64/vc16/lib/opencv_world4100.lib")
    set(opencv_target handeye_opencv)

    add_library(handeye_solver INTERFACE)
    target_include_directories(handeye_solver INTERFACE
        "${EIGEN}" "${CERES}/include" "${CERES}/include/ceres/internal/miniglog")
    target_link_libraries(handeye_solver INTERFACE
        debug "${CERES}/lib/ceres-debug.lib"
        optimized "${CERES}/lib/ceres.lib")
    set(solver_targets handeye_solver)

    set(legacy_dlls
        "${OPENCV}/x64/vc16/bin/opencv_world4100$<$<CONFIG:Debug>:d>.dll"
        "${CERES}/bin/ceres$<$<CONFIG:Debug>:-debug>.dll")
else()
    find_package(OpenCV CONFIG REQUIRED COMPONENTS core)
    if(OpenCV_VERSION VERSION_GREATER_EQUAL 5)
        set(opencv_calibration_components calib geometry objdetect)
    else()
        set(opencv_calibration_components calib3d)
    endif()
    find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgproc imgcodecs ${opencv_calibration_components})
    find_package(Eigen3 CONFIG REQUIRED)
    find_package(glog CONFIG QUIET)
    find_package(Ceres CONFIG REQUIRED)
    set(opencv_target ${OpenCV_LIBS})
    set(solver_targets Eigen3::Eigen Ceres::ceres)
endif()

add_library(HandEyeCalibrationCore STATIC source/HandEyeCalibration.cpp source/HandEyeCalibration.h)
set_target_properties(HandEyeCalibrationCore PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(HandEyeCalibrationCore PUBLIC source PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(HandEyeCalibrationCore PRIVATE ${opencv_target} ${solver_targets})

add_library(HandEyeCalibration SHARED source/HandEyeCalibrationSDK.cpp
    include/HandEyeCalibrationSDK.h include/HandEyeCalibrationParam.h)
target_include_directories(HandEyeCalibration PUBLIC include)
target_link_libraries(HandEyeCalibration PRIVATE HandEyeCalibrationCore)

add_executable(Sample sample/Sample.cpp)
target_include_directories(Sample PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(Sample PRIVATE HandEyeCalibration ${opencv_target})

add_executable(HandEyeCalibrationRunner desktop/CalibrationRunner.cpp)
target_include_directories(HandEyeCalibrationRunner PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(HandEyeCalibrationRunner PRIVATE HandEyeCalibrationCore ${opencv_target})

set(install_path HandEyeCalibration)
install(TARGETS HandEyeCalibration HandEyeCalibrationRunner
    RUNTIME DESTINATION "${install_path}/bin/$<CONFIG>"
    LIBRARY DESTINATION "${install_path}/bin/$<CONFIG>"
    ARCHIVE DESTINATION "${install_path}/lib/$<CONFIG>")
install(DIRECTORY include/ DESTINATION "${install_path}/include")

if(legacy_dlls)
    add_custom_target(HandEyeLegacyRuntime ALL
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${legacy_dlls}
            "$<TARGET_FILE_DIR:HandEyeCalibrationRunner>"
        DEPENDS HandEyeCalibrationRunner
        VERBATIM)
    add_dependencies(Sample HandEyeLegacyRuntime)
    install(FILES ${legacy_dlls} DESTINATION "${install_path}/bin/$<CONFIG>")
endif()

if(WIN32 AND NOT CMAKE_CROSSCOMPILING)
    set(desktop_exe "$<TARGET_FILE_DIR:HandEyeCalibrationRunner>/HandEyeCalibration.Desktop.exe")
    add_custom_target(HandEyeCalibrationDesktop ALL
        COMMAND powershell.exe -NoProfile -ExecutionPolicy Bypass
            -File "${CMAKE_CURRENT_SOURCE_DIR}/desktop/Build-Desktop.ps1"
            -OutputDirectory "$<TARGET_FILE_DIR:HandEyeCalibrationRunner>"
        DEPENDS HandEyeCalibrationRunner
        SOURCES desktop/Program.cs desktop/CalibrationSession.cs
            desktop/Desktop.manifest desktop/Build-Desktop.ps1
        VERBATIM)
    if(TARGET HandEyeLegacyRuntime)
        add_dependencies(HandEyeCalibrationDesktop HandEyeLegacyRuntime)
    endif()
    install(PROGRAMS "${desktop_exe}" DESTINATION "${install_path}/bin/$<CONFIG>")
endif()
