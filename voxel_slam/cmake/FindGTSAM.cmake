# 查找 GTSAM。Ubuntu 的 GTSAMConfig.cmake 会导出未安装的 CppUnitLite，
# 因此本模块直接定位头文件和 libgtsam，并提供 imported target gtsam。

find_path(GTSAM_INCLUDE_DIR
  NAMES gtsam/nonlinear/ISAM2.h
  PATHS /usr/include /usr/local/include)

find_library(GTSAM_LIBRARY
  NAMES gtsam
  PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/lib/aarch64-linux-gnu /usr/local/lib)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(GTSAM
  REQUIRED_VARS GTSAM_LIBRARY GTSAM_INCLUDE_DIR)

if(GTSAM_FOUND AND NOT TARGET gtsam)
  add_library(gtsam UNKNOWN IMPORTED)
  set_target_properties(gtsam PROPERTIES
    IMPORTED_LOCATION "${GTSAM_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${GTSAM_INCLUDE_DIR}")
endif()

mark_as_advanced(GTSAM_INCLUDE_DIR GTSAM_LIBRARY)
