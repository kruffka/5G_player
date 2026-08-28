add_library(imgui OBJECT
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
set(GUI_NTN_MAP_SRC 
    ntn_map/ntn_map_visualizer.cc
    ntn_map/ntn_map_visualizer_h3.cc
    ntn_map/ntn_map_visualizer_draw.cc
    ntn_map/ntn_map_visualizer_io.cc
)
set(GUI_CONFIG_SRC config/mac_gui.cc config/rlc_gui.cc)
set(GUI_GRID_SRC grid/resource_grid.cc)
set(GUI_WATERFALL_SRC waterfall/waterfall.cc)
set(GUI_IQ_CONST_SRC iq_const/iq_const.cc)
set(GUI_STATS_SRC stats/statistics.cc stats/ntn_metrics.cc)

add_library(gui STATIC gui.cc ${GUI_NTN_MAP_SRC} ${GUI_CONFIG_SRC} ${GUI_GRID_SRC} ${GUI_WATERFALL_SRC} ${GUI_IQ_CONST_SRC} ${GUI_STATS_SRC})

# Подключаем ImGui и его бэкенды (GLFW + OpenGL3)
target_link_libraries(gui PRIVATE imgui glfw OpenGL::GL dl sim h3)