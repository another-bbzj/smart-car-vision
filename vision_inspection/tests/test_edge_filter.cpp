#include "bird_view.hpp"
#include <algorithm>
#include <cmath>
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

        // 黑胶带/接缝在掩膜边上通常只咬掉 1~3 px，但 ±2 点切向估计会把这点横向
        // 缺口扭转成十几像素的沿车道跳变（Pure Pursuit 曲率尖峰、预瞄点回卷）。
        // 控制中线改用 config::kCenterTangentSpan 后必须显著收敛。
        std::vector<cv::Point2f> notched;
        for(int i=0;i<80;++i)notched.emplace_back(200.f,500.f-5.f*i);
        const float bite[6]={0.f,1.f,2.f,3.f,2.f,1.f};
        for(int i=0;i<6;++i)notched[30+i].x+=bite[i];
        auto maxAlongJump=[](const std::vector<cv::Point2f>&line){
            float jump=0.f;
            for(std::size_t i=1;i<line.size();++i)
                jump=std::max(jump,std::abs(line[i].y-line[i-1].y));
            return jump;
        };
        const auto narrow=bird::offsetToCenter(notched,96.f,+1,2);
        const auto wide=bird::offsetToCenter(notched,96.f,+1,config::kCenterTangentSpan);
        check(maxAlongJump(narrow)>12.f,"two-sample tangent turns a 3 px tape bite into a large along-lane jump");
        check(maxAlongJump(wide)<8.f,"six-sample tangent keeps the tape bite below 8 px along the lane");
        bool centered=true;
        for(const auto&p:wide)centered&=std::abs(p.x-296.f)<4.f;
        check(centered,"wide-span centerline keeps the half-width offset at the tape bite");

        // 圆弯上对称弦与中点切线平行：加宽切向窗口不能把真实弯道压平。
        const cv::Point2f arcCenter(315.f,300.f);
        constexpr float arcRadius=289.f;
        std::vector<cv::Point2f> arc;
        for(int i=0;i<80;++i){
            const float th=-0.55f+i*(1.1f/79.f);
            arc.emplace_back(arcCenter.x+arcRadius*std::cos(th),arcCenter.y-arcRadius*std::sin(th));
        }
        const auto arcNarrow=bird::offsetToCenter(arc,96.f,-1,2);
        const auto arcWide=bird::offsetToCenter(arc,96.f,-1,config::kCenterTangentSpan);
        bool concentric=arcWide.size()==arcNarrow.size();
        for(std::size_t i=6;concentric&&i+6<arcWide.size();++i){
            const float radius=std::hypot(arcWide[i].x-arcCenter.x,arcWide[i].y-arcCenter.y);
            concentric=std::abs(radius-(arcRadius-96.f))<0.6f && cv::norm(arcWide[i]-arcNarrow[i])<0.6f;
        }
        check(concentric,"a six-sample tangent stays concentric on a curved lane (no flattening)");

        std::cout<<"All edge filter tests passed. Threshold needs camera-data tuning.\n";
        return 0;
    }catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
