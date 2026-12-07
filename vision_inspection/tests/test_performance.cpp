#include "img_handle.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>

// 构造固定顺序的赛道、弯形、三色路障和丢线帧；无需相机即可复测。
std::vector<cv::Mat> makeScenes() {
    std::vector<cv::Mat> frames;
    for (int i=0;i<12;++i) {
        cv::Mat im(480,640,CV_8UC3,cv::Scalar(180,50,20));
        if (i!=7 && i!=8) {
            std::vector<cv::Point> polygon{{200,479},{440,479},{400+i*2,60},{240+i*2,60}};
            cv::fillConvexPoly(im,polygon,cv::Scalar(220,220,220));
            if (i>=2 && i<=5) {
                cv::circle(im,{320,340},18,cv::Scalar(0,0,220),-1);
                cv::circle(im,{310,230},16,cv::Scalar(0,220,220),-1);
                cv::circle(im,{300,130},12,cv::Scalar(0,220,0),-1);
            }
        }
        frames.push_back(im);
    }
    return frames;
}

// 留存检测和控制结果用于严格比较，图片差异只允许是“按需不生成”。
struct Snapshot {
    FrameResult result;
    std::vector<cv::Point> left,right;
    std::vector<std::uint8_t> wire;
};

// 采集固定序列的状态和协议快照；先清空跨帧历史确保可比。
std::vector<Snapshot> snapshot(const std::vector<cv::Mat>& images, TrackMode mode, bool render) {
    resetVisionState();
    ProcessOptions opt; opt.mode=mode; opt.renderDiagnostics=render; opt.curvature.enabled=true;
    std::vector<Snapshot> out;
    for (const auto& im:images) {
        auto r=img_handle(im,false,opt);
        auto bytes=vision_link::encodeTrack(1,123,0,r.wireObservation);
        out.push_back({r,leftLine,rightLine,bytes});
    }
    return out;
}

// 预热后多次处理内存中的同一批图像，不计解码、磁盘、相机或 TCP 网络开销。
double measure(const std::vector<cv::Mat>& images, TrackMode mode, bool render) {
    ProcessOptions opt; opt.mode=mode; opt.renderDiagnostics=render;
    resetVisionState();
    for (const auto& im:images) (void)img_handle(im,false,opt);
    using Clock=std::chrono::steady_clock;
    const auto start=Clock::now();
    for (int repeat=0;repeat<8;++repeat) for (const auto& im:images) (void)img_handle(im,false,opt);
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count()/(8*images.size());
}

int main() {
    try {
        cv::setNumThreads(1); // 固定测试条件，不修改正式程序的线程设置。
        const auto images=makeScenes();
        for (auto mode:{TrackMode::Gray,TrackMode::Hsv}) {
            const auto full=snapshot(images,mode,true), fast=snapshot(images,mode,false);
            for(std::size_t i=0;i<full.size();++i) {
                const auto& a=full[i]; const auto& b=fast[i];
                if(a.left!=b.left || a.right!=b.right || a.wire!=b.wire ||
                   a.result.seedFound!=b.result.seedFound || a.result.seedY!=b.result.seedY ||
                   a.result.cross!=b.result.cross || a.result.ring!=b.result.ring ||
                   a.result.selectedSide!=b.result.selectedSide ||
                   a.result.pursuit.curvature!=b.result.pursuit.curvature ||
                   a.result.obstacles.candidates.size()!=b.result.obstacles.candidates.size())
                    throw std::runtime_error("render mode changed detection or control outputs");
                const auto& ac=a.result.obstacles.candidates; const auto& bc=b.result.obstacles.candidates;
                for(std::size_t j=0;j<ac.size();++j)
                    if(ac[j].color!=bc[j].color || ac[j].center!=bc[j].center || ac[j].stable!=bc[j].stable ||
                       ac[j].confidence!=bc[j].confidence || ac[j].colorPurity!=bc[j].colorPurity)
                        throw std::runtime_error("obstacle output changed");
                if(b.result.overlay.data || b.result.birdImage.data || b.result.obstacles.overlay.data)
                    throw std::runtime_error("unrequested diagnostic image still allocated");
            }
            std::cout<<"PASS: "<<(mode==TrackMode::Hsv?"HSV":"gray")<<" render on/off yields identical edges, states, obstacle scores and protocol bytes\n";
            std::vector<double> fullTimes,fastTimes;
            for(int trial=0;trial<3;++trial) {
                if(trial%2) {fastTimes.push_back(measure(images,mode,false));fullTimes.push_back(measure(images,mode,true));}
                else {fullTimes.push_back(measure(images,mode,true));fastTimes.push_back(measure(images,mode,false));}
            }
            std::sort(fullTimes.begin(),fullTimes.end());std::sort(fastTimes.begin(),fastTimes.end());
            std::cout<<"BENCH "<<(mode==TrackMode::Hsv?"HSV":"gray")<<" render_all_ms="<<fullTimes[1]
                     <<" no_render_ms="<<fastTimes[1]<<" (WSL CPU-only, not Orange Pi FPS)\n";
        }
        // 独立转换与共享 HSV 必须逐像素及逐候选一致。
        for(const auto& im:images) {
            cv::Mat hsv;cv::cvtColor(im,hsv,cv::COLOR_BGR2HSV);
            const auto a=obstacle::detect(im), b=obstacle::detect(im,{},hsv);
            if(cv::norm(a.redMask,b.redMask,cv::NORM_INF)!=0 || cv::norm(a.yellowMask,b.yellowMask,cv::NORM_INF)!=0 ||
               cv::norm(a.greenMask,b.greenMask,cv::NORM_INF)!=0 || a.candidates.size()!=b.candidates.size())
                throw std::runtime_error("shared HSV changed masks");
            for(const auto& d:a.candidates) {
                const cv::Mat& mask=d.color==obstacle::Color::Red?a.redMask:(d.color==obstacle::Color::Yellow?a.yellowMask:a.greenMask);
                std::vector<std::vector<cv::Point>> contours;cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
                for(const auto& contour:contours) if(cv::boundingRect(contour)==d.bbox) {
                    cv::Mat fullMask=cv::Mat::zeros(mask.size(),CV_8UC1);
                    cv::drawContours(fullMask,std::vector<std::vector<cv::Point>>{contour},0,255,cv::FILLED);
                    if(std::abs(cv::mean(mask,fullMask)[0]/255.0-d.colorPurity)>1e-12)
                        throw std::runtime_error("ROI purity differs from original full-frame mask");
                }
            }
        }
        std::cout<<"PASS: shared HSV masks and ROI purity match original full-frame calculation\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
