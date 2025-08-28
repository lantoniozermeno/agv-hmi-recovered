cmake_minimum_required(VERSION 3.8)
project(puzzlebot_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# NUEVO: Buscar el paquete 'urdf' si lo necesitas para otras funcionalidades,
# aunque para solo instalar el archivo no es estrictamente necesario aquí.
# Si tu URDF usa xacro para pre-procesar, necesitarías find_package(urdf) y find_package(xacro)
# find_package(urdf REQUIRED) 

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# Instalar el archivo URDF en la carpeta 'urdf' del directorio 'share' del paquete
install(
  FILES
    urdf/puzzlebot_jetson_lidar.urdf # Asegúrate de que este sea el nombre de tu archivo URDF
  DESTINATION share/${PROJECT_NAME}/urdf
)

# Instalar los archivos de mallas (meshes) en la carpeta 'meshes' del directorio 'share' del paquete
# Asume que tienes una carpeta 'meshes' directamente dentro de la raíz de tu paquete puzzlebot_sim
install(DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
