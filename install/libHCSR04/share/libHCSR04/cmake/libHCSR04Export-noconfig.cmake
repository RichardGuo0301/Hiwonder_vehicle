#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "libHCSR04::libHCSR04" for configuration ""
set_property(TARGET libHCSR04::libHCSR04 APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(libHCSR04::libHCSR04 PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_NOCONFIG "CXX"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/liblibHCSR04.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS libHCSR04::libHCSR04 )
list(APPEND _IMPORT_CHECK_FILES_FOR_libHCSR04::libHCSR04 "${_IMPORT_PREFIX}/lib/liblibHCSR04.a" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
