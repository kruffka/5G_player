#ifndef _GUI_STACK_H_
#define _GUI_STACK_H_

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "config.h"
#include <GLFW/glfw3.h>


#ifdef __cplusplus
extern "C" {
#endif

void show_rlc_config_editor(rlc_config_t *rlc);

void show_mac_gnb_config_editor(gnb_mac_config_t* mac);
void show_mac_ue_config_editor(ue_mac_config_t* mac);

#ifdef __cplusplus
}
#endif

#endif // _GUI_STACK_H_