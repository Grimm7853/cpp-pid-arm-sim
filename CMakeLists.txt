cmake_minimum_required(VERSION 3.16)
project(pig_gui CXX)
set(CMAKE_CXX_STANDARD 17)

# 1. Build SDL3
add_subdirectory(vendors/SDL EXCLUDE_FROM_ALL)

# 2. Build Dear ImGui (core + SDL3 + SDL_Renderer3 backends)
set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendors/imgui)
add_library(imgui STATIC
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_sdl3.cpp
    ${IMGUI_DIR}/backends/imgui_impl_sdlrenderer3.cpp
)
target_include_directories(imgui PUBLIC
    ${IMGUI_DIR}
    ${IMGUI_DIR}/backends
)
target_link_libraries(imgui PUBLIC SDL3::SDL3)

# 3. Your executable
add_executable(pid_gui ./main.cpp)
target_link_libraries(pid_gui PRIVATE imgui SDL3::SDL3)