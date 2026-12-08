cmake_minimum_required(VERSION 3.21)
project(AEROBOT_Z LANGUAGES CXX)

find_package(OpenGL REQUIRED)
find_package(glfw3 CONFIG REQUIRED)
find_package(GLEW REQUIRED)
find_package(glm CONFIG REQUIRED)
find_package(Bullet CONFIG REQUIRED)
find_package(GLUT REQUIRED)

add_executable(aerobot_z_test aerobot_z_opengl_agv_working.cpp)
target_compile_features(aerobot_z_test PRIVATE cxx_std_14)
if(MSVC)
    target_compile_options(aerobot_z_test PRIVATE /utf-8)
endif()

target_link_libraries(aerobot_z_test PRIVATE
    glfw GLEW::GLEW glm::glm BulletDynamics BulletCollision LinearMath
    GLUT::GLUT OpenGL::GL OpenGL::GLU
)

configure_file(textures/warehouse-floor.png textures/warehouse-floor.png COPYONLY)
set_property(TARGET aerobot_z_test PROPERTY VS_DEBUGGER_WORKING_DIRECTORY
    "${CMAKE_CURRENT_BINARY_DIR}"
)
