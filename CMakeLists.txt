cmake_minimum_required(VERSION 3.16)
project(MotorFisicasRT LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# En Windows: runtime de C++ estatico -> el .exe funciona sin instalar "Visual C++ Redistributable".
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
set(USE_MSVC_RUNTIME_LIBRARY_DLL OFF CACHE BOOL "" FORCE)

option(MOTOR_BUILD_APP "Compilar la aplicacion con ventana (requiere GLFW)" ON)

# --- Motor de fisicas (sin dependencias) ---
add_library(motor_fisicas STATIC
  src/physics/Collision.cpp
  src/physics/World.cpp
  src/app/Scenes.cpp
)
target_include_directories(motor_fisicas PUBLIC src)
if(MSVC)
  target_compile_options(motor_fisicas PRIVATE /W3 /fp:fast)
else()
  target_compile_options(motor_fisicas PRIVATE -Wall -Wextra -O2)
endif()

# --- Prueba automatica de la fisica (sin ventana) ---
add_executable(physics_selftest tests/physics_selftest.cpp)
target_link_libraries(physics_selftest PRIVATE motor_fisicas)

# --- Aplicacion con ray tracing ---
if(MOTOR_BUILD_APP)
  # GLFW: si ya esta instalada en el sistema se usa; si no (lo normal en Windows), se descarga sola.
  find_package(glfw3 3.3 QUIET)
  if(NOT glfw3_FOUND)
    message(STATUS "Descargando GLFW 3.4 ...")
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw
      URL https://github.com/glfw/glfw/archive/refs/tags/3.4.tar.gz
      DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(glfw)
  endif()

  find_package(OpenGL REQUIRED)

  add_executable(MotorFisicasRT
    src/main.cpp
    src/render/GL.cpp
    src/render/Bvh.cpp
    src/render/Renderer.cpp
  )
  target_link_libraries(MotorFisicasRT PRIVATE motor_fisicas glfw OpenGL::GL)
  if(MSVC)
    target_compile_options(MotorFisicasRT PRIVATE /W3)
    target_compile_definitions(MotorFisicasRT PRIVATE _CRT_SECURE_NO_WARNINGS)
    # Ejecutable de consola + ventana: la consola muestra los controles y errores.
    set_property(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT MotorFisicasRT)
  else()
    target_compile_options(MotorFisicasRT PRIVATE -Wall -Wextra -O2)
  endif()
  if(MINGW)
    target_link_options(MotorFisicasRT PRIVATE -static)
  endif()
endif()
