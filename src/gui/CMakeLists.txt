add_library(imgui OBJECT
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)

include_directories(${imgui_SOURCE_DIR}/)
include_directories(${imgui_SOURCE_DIR}/backends)

add_library(gui STATIC main_gui.cc rlc_gui.cc mac_gui.cc)

# Подключаем ImGui и его бэкенды (GLFW + OpenGL3)
target_link_libraries(gui PRIVATE imgui glfw OpenGL::GL dl)