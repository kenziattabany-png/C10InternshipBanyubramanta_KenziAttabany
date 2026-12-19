cmake_minimum_required(VERSION 3.8)
project(banyu_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  materials
  meshes
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/mechanism_controller.py
  scripts/barcode_reader.py
  scripts/qr_wall_detector.py
  scripts/camera_split_view.py
  scripts/camera_down_view.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
