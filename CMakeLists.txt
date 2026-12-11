cmake_minimum_required(VERSION 3.16)
project(Domino CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 中文注释用 UTF-8 保存；MSVC 必须加 /utf-8，否则会乱码或报错
if(MSVC)
  add_compile_options(/utf-8 /W3)
  add_compile_definitions(_USE_MATH_DEFINES NOMINMAX)
endif()

find_package(OpenGL REQUIRED)

# 优先用系统/vcpkg 的 GLUT；找不到就用 third_party/freeglut（Windows 预编译版）
find_package(GLUT QUIET)
if(NOT GLUT_FOUND)
  set(FG ${CMAKE_SOURCE_DIR}/third_party/freeglut)
  if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(FG_LIB ${FG}/lib/x64/freeglut.lib)
    set(FG_DLL ${FG}/bin/x64/freeglut.dll)
  else()
    set(FG_LIB ${FG}/lib/freeglut.lib)
    set(FG_DLL ${FG}/bin/freeglut.dll)
  endif()
  if(NOT EXISTS ${FG_LIB})
    message(FATAL_ERROR "没找到 GLUT：请按 README 把 freeglut 放到 third_party/freeglut")
  endif()
  add_library(GLUT::GLUT UNKNOWN IMPORTED)
  set_target_properties(GLUT::GLUT PROPERTIES
    IMPORTED_LOCATION ${FG_LIB}
    INTERFACE_INCLUDE_DIRECTORIES ${FG}/include
    INTERFACE_LINK_DIRECTORIES ${FG_LIB}/..)
endif()

file(GLOB_RECURSE SRC CONFIGURE_DEPENDS src/*.cpp src/*.h)
add_executable(domino ${SRC})
target_include_directories(domino PRIVATE src)
target_link_libraries(domino PRIVATE GLUT::GLUT OpenGL::GL OpenGL::GLU)

if(DEFINED FG_DLL AND EXISTS ${FG_DLL})
  add_custom_command(TARGET domino POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${FG_DLL} $<TARGET_FILE_DIR:domino>)
endif()
