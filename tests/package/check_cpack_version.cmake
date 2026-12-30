# Compares the version in the CPack settings of the library's build with the
# version of the library.
#
#   cmake -DCPACK_CONFIG=<CPackConfig.cmake> -DVERSION=<major.minor.patch>
#         -P check_cpack_version.cmake
include("${CPACK_CONFIG}")
set(cpack_version "${CPACK_PACKAGE_VERSION_MAJOR}.${CPACK_PACKAGE_VERSION_MINOR}.${CPACK_PACKAGE_VERSION_PATCH}")
if(NOT cpack_version STREQUAL VERSION)
    message(FATAL_ERROR "CPack packages version ${cpack_version} of a library "
        "of version ${VERSION}")
endif()
