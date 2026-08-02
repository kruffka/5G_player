#include "ntn_map_visualizer.h"
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

void NTN_MapVisualizer::handleGlobeRotation() {
    if(!ImGui::IsWindowHovered()) return;
    ImGuiIO& io=ImGui::GetIO();
    
    if(io.MouseWheel!=0){
        target_globe_zoom_*=(io.MouseWheel>0)?1.12:0.88;
        target_globe_zoom_=std::max(0.3,std::min(target_max_zoom_, target_globe_zoom_));
    }
    
    if(ImGui::IsMouseDragging(ImGuiMouseButton_Right)){
        ImVec2 d=ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
        
        // Экспоненциальное замедление вращения при приближении
        float rotation_speed = std::exp(-target_globe_zoom_ * 0.1f);
        rotation_speed = std::clamp(rotation_speed, 0.05f, 2.0f);
        
        // При очень сильном приближении вращение почти останавливается
        if (target_globe_zoom_ > 10.0f) {
            rotation_speed *= (10.0f / target_globe_zoom_);
        }
        
        target_globe_rot_x_ -= d.x * 0.3f * rotation_speed;
        target_globe_rot_y_ += d.y * 0.3f * rotation_speed;
        target_globe_rot_y_ = std::max(-85.0, std::min(85.0, target_globe_rot_y_));
        
        ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
    }
}

void NTN_MapVisualizer::handleScrollZoom() {
    if(!ImGui::IsWindowHovered()) return;
    ImGuiIO& io=ImGui::GetIO();
    
    if(io.MouseWheel!=0){
        ImVec2 m=ImGui::GetMousePos();
        ImVec2 ws=ImGui::GetWindowSize(), wp=ImGui::GetWindowPos();
        double cx=wp.x+ws.x*0.5, cy=wp.y+ws.y*0.5;
        double oz=target_zoom_;
        target_zoom_*=(io.MouseWheel>0)?1.12:0.88;
        target_zoom_=std::max(0.05,std::min(100.0,target_zoom_));
        double r=target_zoom_/oz;
        target_pan_.x=m.x-r*(m.x-cx-target_pan_.x)-cx;
        target_pan_.y=m.y-r*(m.y-cy-target_pan_.y)-cy;
    }
    
    if(ImGui::IsMouseDragging(ImGuiMouseButton_Right)){
        ImVec2 d=ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
        
        // Экспоненциальное замедление при приближении
        float pan_speed = std::exp(-target_zoom_ * 0.15f);
        pan_speed = std::clamp(pan_speed, 0.05f, 2.0f);
        
        // Дополнительно: если зум очень маленький, ограничиваем скорость
        if (target_zoom_ < 0.3f) {
            pan_speed = std::min(pan_speed, 1.5f);
        }
        
        target_pan_.x += d.x * pan_speed;
        target_pan_.y += d.y * pan_speed;
        
        ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
    }
}


bool NTN_MapVisualizer::loadEarthTexture(const std::string& path) {
    int w,h,ch;
    unsigned char* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
    if(!data) return false;
    if(w>8192||h>8192){stbi_image_free(data); return false;}
    
    if(earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    glGenTextures(1, &earth_texture_id_);
    glBindTexture(GL_TEXTURE_2D, earth_texture_id_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    stbi_image_free(data);
    texture_width_=w; texture_height_=h; texture_loaded_=true;
    return true;
}

void NTN_MapVisualizer::createProceduralTexture() {
    const int W=2048, H=1024;
    std::vector<unsigned char> px(W*H*4);
    for(int y=0;y<H;y++) for(int x=0;x<W;x++){
        int i=(y*W+x)*4;
        double lon=(double)x/W*360-180, lat=90-(double)y/H*180;
        bool land=false;
        if(lon>-170&&lon<-50&&lat>15&&lat<75)land=true;
        if(lon>-80&&lon<-35&&lat>-55&&lat<10)land=true;
        if(lon>-10&&lon<40&&lat>35&&lat<70)land=true;
        if(lon>-20&&lon<50&&lat>-35&&lat<35)land=true;
        if(lon>40&&lon<180&&lat>5&&lat<75)land=true;
        if(lon>110&&lon<155&&lat>-40&&lat<-10)land=true;
        if(lat<-65)land=true;
        px[i]=land?50:18; px[i+1]=land?115:30; px[i+2]=land?50:65; px[i+3]=255;
    }
    if(earth_texture_id_)glDeleteTextures(1,&earth_texture_id_);
    glGenTextures(1,&earth_texture_id_); glBindTexture(GL_TEXTURE_2D,earth_texture_id_);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,W,H,0,GL_RGBA,GL_UNSIGNED_BYTE,px.data());
    texture_width_=W; texture_height_=H; texture_loaded_=true;
}

unsigned int NTN_MapVisualizer::createGlowTexture() {
    const int S=64; unsigned char d[S][S][4];
    for(int y=0;y<S;y++) for(int x=0;x<S;x++){
        float dx=(x-S/2)/(S/2.0f), dy=(y-S/2)/(S/2.0f);
        float dist=std::sqrt(dx*dx+dy*dy), a=std::max(0.0f,1.0f-dist);
        a=a*a;
        d[y][x][0]=255; d[y][x][1]=200; d[y][x][2]=100; d[y][x][3]=(unsigned char)(a*255);
    }
    unsigned int t; glGenTextures(1,&t); glBindTexture(GL_TEXTURE_2D,t);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,S,S,0,GL_RGBA,GL_UNSIGNED_BYTE,d);
    return t;
}