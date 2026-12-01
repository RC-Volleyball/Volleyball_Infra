install(PROGRAMS vbi_trace.py
    DESTINATION "${CMAKE_INSTALL_DATADIR}/vbi/trace")
install(DIRECTORY sql
    DESTINATION "${CMAKE_INSTALL_DATADIR}/vbi/trace")

set(_vbi_trace_wrapper "${CMAKE_CURRENT_BINARY_DIR}/vbi-trace")
file(WRITE "${_vbi_trace_wrapper}"
    "#!/usr/bin/env bash\nset -euo pipefail\nSCRIPT_PATH=\"$(readlink -f \"\${BASH_SOURCE[0]}\")\"\nSCRIPT_DIR=\"$(dirname \"\${SCRIPT_PATH}\")\"\nexec python3 \"\${SCRIPT_DIR}/../${CMAKE_INSTALL_DATADIR}/vbi/trace/vbi_trace.py\" \"$@\"\n")
install(PROGRAMS "${_vbi_trace_wrapper}"
    DESTINATION "${CMAKE_INSTALL_BINDIR}")
unset(_vbi_trace_wrapper)
