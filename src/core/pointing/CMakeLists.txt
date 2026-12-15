# Bundle the model in the native library, including for offline/clean builds.
get_target_property(wmmDir NOAA::WMM SOURCE_DIR)
set(model "${wmmDir}/WMM2025.COF")
set(coefficients "${CMAKE_CURRENT_BINARY_DIR}/WmmCoefficients.inc")
add_custom_command(OUTPUT "${coefficients}"
    COMMAND "${CMAKE_COMMAND}" "-DINPUT=${model}" "-DOUTPUT=${coefficients}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/CompileWmm.cmake"
    DEPENDS "${model}" "${CMAKE_CURRENT_SOURCE_DIR}/CompileWmm.cmake"
    COMMENT "Compiling WMM geomagnetic coefficients"
    VERBATIM)

add_library(stelPointing STATIC
    WorldMagneticModel.cpp WorldMagneticModel.hpp "${coefficients}"
    AttitudeEstimator.cpp AttitudeEstimator.hpp
    ISensorProvider.hpp PointingManager.cpp PointingManager.hpp)
target_include_directories(stelPointing PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(stelPointing PUBLIC Qt${QT_VERSION_MAJOR}::Gui PRIVATE NOAA::WMM)
if(ANDROID)
    target_sources(stelPointing PRIVATE AndroidSensors.cpp AndroidSensors.hpp)
    target_link_libraries(stelPointing PRIVATE android)
endif()
