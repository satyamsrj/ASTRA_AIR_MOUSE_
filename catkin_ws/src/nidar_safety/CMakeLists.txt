cmake_minimum_required(VERSION 3.0.2)
project(nidar_safety)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/flight_envelope_guard.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Plain file, not a PROGRAM: clearance.py is imported by flight_envelope_guard.py from its own
# directory, so it must sit next to it but must not be installed/relayed as an executable.
install(FILES scripts/clearance.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
