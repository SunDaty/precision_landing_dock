# Finds MAVLink v2.0 C headers (ardupilotmega/mavlink.h) and exposes Mavlink::Mavlink.

find_path(MAVLINK_INCLUDE_DIR
  NAMES ardupilotmega/mavlink.h
  HINTS
    "${MAVLINK_INCLUDE_DIR}"
    "$ENV{MAVLINK_INCLUDE_DIR}"
    "/home/nxd/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"
    "/usr/local/include/mavlink/v2.0"
    "/usr/include/mavlink/v2.0"
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(Mavlink
  REQUIRED_VARS MAVLINK_INCLUDE_DIR
)

if(Mavlink_FOUND AND NOT TARGET Mavlink::Mavlink)
  add_library(Mavlink::Mavlink INTERFACE IMPORTED)
  set_target_properties(Mavlink::Mavlink PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${MAVLINK_INCLUDE_DIR}"
  )
endif()
