add_library(noaaWmm STATIC EXCLUDE_FROM_ALL GeomagnetismLibrary.c GeomagnetismHeader.h)
add_library(NOAA::WMM ALIAS noaaWmm)
target_include_directories(noaaWmm PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
set_target_properties(noaaWmm PROPERTIES AUTOMOC OFF POSITION_INDEPENDENT_CODE ON FOLDER "src/external")
