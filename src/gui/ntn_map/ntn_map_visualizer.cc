#include "ntn_map_visualizer.h"

NTN_MapVisualizer& NTN_MapVisualizer::getInstance() {
    static NTN_MapVisualizer instance;
    return instance;
}

NTN_MapVisualizer::~NTN_MapVisualizer() {
    if (earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    if (glow_texture_id_) glDeleteTextures(1, &glow_texture_id_);
}

void NTN_MapVisualizer::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    const char* paths[] = {"../assets/earth_day.jpg", "../assets/earth_night.jpg",  "../assets/earth.jpg"};
    for (const char* p : paths) {
        if (loadEarthTexture(p)) { printf("[NTN] Map: %s\n", p); break; }
    }
    if (!texture_loaded_) createProceduralTexture();
    
    glow_texture_id_ = createGlowTexture();
    
    Satellite_gNB sat1;
    sat1.id = 1; sat1.altitude_km = LEO_ALTITUDE_KM;
    sat1.inclination = DEG2RAD(53.0); sat1.raan = DEG2RAD(45.0);
    double sma = EARTH_RADIUS_KM + sat1.altitude_km;
    sat1.mean_motion = std::sqrt(GRAVITATIONAL_CONSTANT / (sma * sma * sma));
    
    Cell c1; c1.id=1; c1.center_lat=0; c1.center_lon=0; c1.satellite_id=1; c1.load=0.3;
    Cell c2; c2.id=2; c2.center_lat=1.5; c2.center_lon=1; c2.satellite_id=1; c2.load=0.5;
    Cell c3; c3.id=3; c3.center_lat=-1; c3.center_lon=-0.5; c3.satellite_id=1; c3.load=0.2;
    sat1.cells = {c1, c2, c3};
    
    satellites_ = {sat1};
    
    std::mt19937 rng(42);
    for (int i = 0; i < 15; ++i) {
        UserEquipment ue;
        ue.id = i+1;
        ue.latitude = std::uniform_real_distribution<double>(-4,4)(rng);
        ue.longitude = std::uniform_real_distribution<double>(-3,9)(rng);
        ue.is_connected = true;
        ue.rsrp = -85 + rand()%15; ue.rsrq = -10 + rand()%5; ue.sinr = 8 + rand()%12;
        ue.animation_phase = (rand()%100)/100.0f * 6.28f;
        
        double min_d=1e9;
        for(auto& s:satellites_) for(auto& c:s.cells){
            double d=std::hypot(ue.latitude-c.center_lat, ue.longitude-c.center_lon);
            if(d<min_d){min_d=d; ue.serving_cell_id=c.id;}
        }
        ues_.push_back(ue);
        for(auto& s:satellites_) for(auto& c:s.cells)
            if(c.id==ue.serving_cell_id) c.ue_list.push_back(ue.id);
    }
    for(auto& s:satellites_){s.total_ue_count=0; for(auto& c:s.cells) s.total_ue_count+=c.ue_list.size();}
    
    target_zoom_=zoom_level_; target_pan_=pan_offset_;
    target_globe_zoom_=globe_zoom_;
    target_globe_rot_x_=globe_rotation_x_;
    target_globe_rot_y_=globe_rotation_y_;
    
    printf("[NTN] Init: %zu sats, %zu UEs\n", satellites_.size(), ues_.size());
}

void NTN_MapVisualizer::updateSimulation(double delta_time) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if(is_paused_) return;
    sim_time_+=delta_time*sim_speed_;
    
    for(auto& sat:satellites_){
        double ma=sat.mean_anomaly_0+sat.mean_motion*sim_time_;
        double lat=std::asin(std::sin(sat.inclination)*std::sin(ma));
        double lon=sat.raan+std::atan2(std::cos(sat.inclination)*std::sin(ma),std::cos(ma));
        sat.latitude=RAD2DEG(lat); sat.longitude=RAD2DEG(lon);
        while(sat.longitude>180)sat.longitude-=360;
        while(sat.longitude<-180)sat.longitude+=360;
        for(auto& c:sat.cells){
            c.center_lat=sat.latitude+(c.id%3-1)*1.5;
            c.center_lon=sat.longitude+(c.id%2)*1.2;
        }
    }
    for(auto& ue:ues_){
        double min_d=1e9; int best=ue.serving_cell_id;
        for(auto& s:satellites_) for(auto& c:s.cells){
            double d=std::hypot(ue.latitude-c.center_lat,ue.longitude-c.center_lon);
            if(d<min_d){min_d=d; best=c.id;}
        }
        ue.serving_cell_id=best;
    }
    for(auto& s:satellites_){s.total_ue_count=0; for(auto& c:s.cells)s.total_ue_count+=c.ue_list.size();}
}

void show_map_window() {
    auto& viz=NTN_MapVisualizer::getInstance();
    static bool init=false;
    if(!init){viz.initialize(); init=true;}
    static auto last=std::chrono::steady_clock::now();
    auto now=std::chrono::steady_clock::now();
    double dt=std::chrono::duration<double>(now-last).count();
    last=now; if(dt>0.1)dt=0.016;
    viz.updateSimulation(dt);
    viz.render();
}