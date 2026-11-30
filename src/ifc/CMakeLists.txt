cmake_minimum_required(VERSION 3.20)
project(ifc)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/calibration_panel.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME calibration_panel
)

ament_package()
