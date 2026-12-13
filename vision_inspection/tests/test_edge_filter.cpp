#include "bird_view.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>

void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);std::cout<<"PASS: "<<message<<'\n';}
int main(){
    try{
        std::vector<cv::Point2f> straight;
        for(int i=0;i<15;++i)straight.emplace_back(200.f,450.f-i*5.f);
        auto noisy=straight; noisy[7].x+=18.f;
        auto clean=bird::suppressLateralSpikes(noisy,1,4.f);
        check(std::abs(clean[7].x-straight[7].x)<1e-4f,"isolated distant lateral spike is suppressed");
        check(clean[7].y==noisy[7].y,"filter preserves longitudinal position");
        auto edge=straight;
        for(int i=8;i<15;++i)edge[i].x+=10.f;
        auto corner=bird::suppressLateralSpikes(edge,1,4.f);
        check(corner[8].x==edge[8].x && corner[11].x==edge[11].x,"sustained lateral step is preserved as a real corner");
        check(bird::suppressLateralSpikes(straight,0,4.f)==straight,"radius zero disables filtering");
        check(bird::suppressLateralSpikes(straight,1,0.f)==straight,"zero threshold disables filtering");
        std::vector<cv::Point2f> shortLine{{10,10},{11,5}};
        check(bird::suppressLateralSpikes(shortLine,2,4.f)==shortLine,"short edge is returned unchanged");
        std::cout<<"All edge filter tests passed. Threshold needs camera-data tuning.\n";
        return 0;
    }catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
