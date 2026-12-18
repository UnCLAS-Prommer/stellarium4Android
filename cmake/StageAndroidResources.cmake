# Install the same runtime files as the desktop package, including generated data.
SET(install_dir "${PACKAGE_DIR}/runtime-install")
FILE(REMOVE_RECURSE "${install_dir}")
EXECUTE_PROCESS(
     COMMAND "${CMAKE_COMMAND}" --install "${BUILD_DIR}"
          --prefix "${install_dir}" --component RuntimeData --config "${CONFIG}"
     RESULT_VARIABLE install_result
     OUTPUT_VARIABLE install_output
     ERROR_VARIABLE install_error
)
IF(NOT install_result EQUAL 0)
     MESSAGE(FATAL_ERROR "Cannot stage Android runtime data:\n${install_output}\n${install_error}")
ENDIF()

FILE(COPY "${SOURCE_DIR}/android/" DESTINATION "${PACKAGE_DIR}")
# Keep AGP, AndroidX, Java and packaging settings in sync with the selected Qt.
FILE(READ "${QT_ANDROID_TEMPLATE}" qt_gradle_template)
FILE(READ "${SOURCE_DIR}/android/stellarium-assets.gradle" stellarium_gradle_extension)
FILE(WRITE "${PACKAGE_DIR}/build.gradle"
     "${qt_gradle_template}\n${stellarium_gradle_extension}")
FILE(MAKE_DIRECTORY "${PACKAGE_DIR}/assets")
FILE(REMOVE_RECURSE "${PACKAGE_DIR}/assets/stellarium")
FILE(RENAME "${install_dir}/${DATA_DIR}" "${PACKAGE_DIR}/assets/stellarium")
FILE(REMOVE_RECURSE "${install_dir}")

# androiddeployqt overlays the template. Remove our previous asset tree so deleted
# resources cannot survive an incremental build; leave Qt's own assets untouched.
FILE(REMOVE_RECURSE "${ANDROID_BUILD_DIR}/assets/stellarium")
FILE(WRITE "${PACKAGE_DIR}/resources.stamp" "Runtime data staged for ${CONFIG}\n")
