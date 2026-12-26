#include "analysis.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <vector>
#include "prefetch.hpp"
using Clock=std::chrono::steady_clock;
using Milliseconds=std::chrono::duration<double,std::milli>;
struct Sample {
    double pipelineMs;
    bool lead, lanes, proximity, drift, start;
};
int main(int argc,char** argv) {
    const std::string mode = argc==5 ? argv[4] : "";
    if (argc!=4 && (argc!=5 || (mode!="--edge" && mode!="--sequential-edge"))) {
        std::cerr<<"Usage: bench INPUT_VIDEO OUTPUT_PREFIX EXPECTED_FRAME_COUNT [--edge | --sequential-edge]\n";
        return 2;
    }
    cv::setNumThreads(4);
    cv::VideoCapture input(argv[1],cv::CAP_FFMPEG);
    if(!input.isOpened()) return 3;
    double fps=input.get(cv::CAP_PROP_FPS);
    if (!(fps>0 && fps<250)) return 3;
    Analyzer analyzer("cascade_fcw.xml");
    std::vector<Sample> samples;
    cv::Mat decoded, frame;
    auto begin=Clock::now();
    std::optional<PrefetchReader> prefetch;
    if (mode=="--edge") prefetch.emplace(input);
    while(prefetch ? prefetch->read(decoded) : input.read(decoded)) {
        auto t=Clock::now();
        Result r;
        if (!mode.empty()) r=analyzer.processEdge(decoded,1/fps);
        else {
            cv::resize(decoded,frame,{1280,720},0,0,cv::INTER_AREA);
            r=analyzer.process(frame,1/fps);
        }
        double ms=Milliseconds(Clock::now()-t).count();
        samples.push_back({ms,!r.lead.empty(),r.lane.valid,r.fcw,r.lane.warning.find("Departing")==0,r.start=="Lead moved off"});
    }
    double seconds=Milliseconds(Clock::now()-begin).count()/1000;
    if(samples.size()!=static_cast<size_t>(std::stoi(argv[3]))) return 4;
    std::ofstream data(std::string(argv[2])+".csv");
    data<<"ms,lead,lanes,fcw,ldw,start\n";
    for(const auto& s:samples)data<<s.pipelineMs<<','<<s.lead<<','<<s.lanes<<','<<s.proximity<<','<<s.drift<<','<<s.start<<'\n';
    std::cout<<argv[2]<<','<<samples.size()<<','<<seconds<<','<<samples.size()/seconds<<','<<fps<<'\n';
    return data?0:5;
}
