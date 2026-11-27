set(BOARD_REVISIONS "ram"
                    "xip"
                    "prot"
                    )
if(NOT DEFINED BOARD_REVISION)
  set(BOARD_REVISION "ram")
else()
  if(NOT BOARD_REVISION IN_LIST BOARD_REVISIONS)
    message(FATAL_ERROR "${BOARD_REVISION} is not a valid revision for ls1028_evb.
                          Accepted revisions: ${BOARD_REVISIONS}")
  endif()
endif()

list(APPEND EXTRA_DTC_FLAGS "-Wno-unique_unit_address_if_enabled")
