#include "analysis.hpp"
#include <windows.h>
#include <filesystem>
#include <fstream>
#include <deque>
#include <iomanip>
#include <iostream>
#include <stdexcept>
namespace fs=std::filesystem;
using namespace cv;
static fs::path projectRoot() {
    wchar_t file[32768]; DWORD n=GetModuleFileNameW(nullptr,file,32768);
    return fs::path(std::wstring(file,n)).parent_path().parent_path();
}
static void label(Mat& frame,const std::string& str,Point pos,double scale,Scalar color,int weight=1) {
    putText(frame,str,pos,FONT_HERSHEY_SIMPLEX,scale,color,weight,LINE_AA);
}
struct Event {
    double time;
    std::string text;
    bool alert;
};
class EventLog {
    std::deque<Event> entries;
    bool previousFCW=false, previousArmed=false, previousStart=false;
    std::string previousLane;
    void add(double time,const std::string& text,bool alert=false) {
        entries.push_back({time,text,alert});
        if(entries.size()>3) entries.pop_front();
    }
public:
    void update(const Result& r,double time) {
        if(entries.empty()) add(time,"Replay started");
        if(r.fcw && !previousFCW) add(time,format("FCW   Close lead (~%.1f m)",r.distance),true);
        if(!r.fcw && previousFCW) add(time,"FCW   Indication ended");
        if(r.lane.warning.find("Departing")==0 && r.lane.warning!=previousLane)
            add(time,"LDW   "+r.lane.warning,true);
        bool armed=r.start=="Watching stopped lead", start=r.start=="Lead moved off";
        if(armed && !previousArmed) add(time,"FVCW   Waiting behind lead");
        if(start && !previousStart) add(time,"FVCW   Lead moved off",true);
        previousFCW=r.fcw; previousLane=r.lane.warning;
        previousArmed=armed; previousStart=start;
    }
    void draw(Mat& out) const {
        Rect box(1285,16,610,56+43*int(entries.size()));
        Mat panel=out(box);
        addWeighted(panel,.21,Mat(panel.size(),panel.type(),Scalar(35,32,25)),.79,0,panel);
        label(out,"RECENT EVENTS",box.tl()+Point(18,34),.74,Scalar(213,218,211),2);
        int y=box.y+78;
        for(auto& e:entries) {
            int tenths=int(e.time*10);
            label(out,format("%02d:%02d.%d",tenths/600,(tenths/10)%60,tenths%10),Point(box.x+18,y),.77,Scalar(215,215,207),2);
            label(out,e.text,Point(box.x+145,y),.78,e.alert?Scalar(104,193,255):Scalar(246,246,240),2);
            y+=43;
        }
    }
};
static const Size displaySize(1920,1200);
static Mat render(const Mat& input,const Result& r,int frame,double fps,EventLog& log,bool fixture=false) {
    const Scalar mint(167,219,90), warn(69,117,255),white(241,245,245), muted(190,194,188);
    Mat out(displaySize,CV_8UC3,Scalar(34,30,24));
    Mat road=out(Rect(0,0,1920,1080));
    resize(input,road,road.size(),0,0,INTER_LINEAR);
    // Detection uses calibrated 1280x720 coordinates; all annotations are drawn at HD.
    auto xy=[](double x,double y){return Point(cvRound(1.5*x),cvRound(1.5*y));};
    const Rect leadBox(xy(r.lead.x,r.lead.y),xy(r.lead.br().x,r.lead.br().y));
    const Scalar laneColor(115,203,86);
    const Lane& lane=r.lane;
    if (lane.valid) {
        // A pair can intersect near the horizon. Start the fill at the first
        // ordered scanline and keep it inside the measured vertical extent.
        double farWidth=lane.right.top-lane.left.top;
        double nearWidth=lane.right.bottom-lane.left.bottom;
        double t=farWidth<0 ? -farWidth/(nearWidth-farWidth) : 0.;
        double farY=422+t*(565-422);
        Point vertices[]={xy(lane.left.top+t*(lane.left.bottom-lane.left.top),farY),
                          xy(lane.right.top+t*(lane.right.bottom-lane.right.top),farY),
                          xy(lane.right.bottom,565),xy(lane.left.bottom,565)};
        Rect patch=boundingRect(std::vector<Point>(vertices,vertices+4)) & Rect(0,0,road.cols,road.rows);
        if (!patch.empty()) {
            Mat mask=Mat::zeros(patch.size(),CV_8U);
            for (auto& v:vertices) v-=patch.tl();
            fillConvexPoly(mask,vertices,4,Scalar(255));
            Rect cutout=(leadBox & patch)-patch.tl();
            if(!cutout.empty()) mask(cutout).setTo(0);
            Mat area=road(patch), tint;
            addWeighted(area,.77,Mat(area.size(),area.type(),laneColor),.23,0,tint);
            tint.copyTo(area,mask);
        }
    }
    auto boundary=[&](const Boundary& edge,bool warning) {
        if(edge.recent()) line(road,xy(edge.top,422),xy(edge.bottom,565),
                               warning?warn:mint,warning?6:3,LINE_AA);
    };
    boundary(lane.left,lane.warning=="Departing left");
    boundary(lane.right,lane.warning=="Departing right");
    Rect roi(xy(vehicleSearchRegion.x,vehicleSearchRegion.y),
             xy(vehicleSearchRegion.br().x,vehicleSearchRegion.br().y));
    Scalar roiColor(238,197,104);
    rectangle(road,roi,roiColor,5,LINE_AA);
    for(int xSide:{0,1}) for(int ySide:{0,1}) {
        Point corner(roi.x+xSide*(roi.width-1),roi.y+ySide*(roi.height-1));
        line(road,corner,corner+Point(xSide?-24:24,0),roiColor,8,LINE_AA);
        line(road,corner,corner+Point(0,ySide?-24:24),roiColor,8,LINE_AA);
    }
    constexpr double roiLabelScale=1.42;
    constexpr int roiLabelWeight=3;
    int baseline=0;
    Size ink=getTextSize("Vehicle ROI",FONT_HERSHEY_SIMPLEX,roiLabelScale,roiLabelWeight,&baseline);
    Rect tag(roi.x,roi.y-ink.height-baseline-12,ink.width+22,ink.height+baseline+12);
    rectangle(road,tag,Scalar(37,41,39),FILLED);
    label(road,"Vehicle ROI",tag.tl()+Point(11,6+ink.height),roiLabelScale,roiColor,roiLabelWeight);
    if (!r.lead.empty()) {
        Rect box=leadBox;
        rectangle(road,box,r.fcw?warn:mint,3,LINE_AA);
        Rect bg(box.x,box.y-38,210,38);
        rectangle(road,bg,Scalar(37,41,39),FILLED);
        label(road,format("Lead  ~%.1f m",r.distance),bg.tl()+Point(8,28),.81,white,2);
    }
    std::string title=fixture?"CONTROLLED TEST   /   Simulated lead departure":
        format("PC REPLAY   %02d:%02d   #%d",int(frame/fps)/60,int(frame/fps)%60,frame+1);
    rectangle(road,Rect(24,16,fixture?770:452,55),Scalar(37,41,39),FILLED);
    label(road,title,Point(39,54),.9,white,2);
    log.update(r,frame/fps); log.draw(road);
    if (r.start=="Lead moved off") {
        const Scalar amber(57,197,255), charcoal(28,39,44);
        const Rect banner(38,190,735,108);
        rectangle(road,banner,charcoal,FILLED);
        rectangle(road,Rect(banner.x,banner.y,10,banner.height),amber,FILLED);
        arrowedLine(road,Point(99,271),Point(99,216),amber,8,LINE_AA,0,.35);
        label(road,"Lead vehicle moving off",Point(149,259),1.47,white,3);
        if (!leadBox.empty()) rectangle(road,leadBox,amber,8,LINE_AA);
    }
    auto panel=[&](int x,const std::string& name,const std::string& value,bool active) {
        label(out,name,Point(x,1121),.78,muted,2);
        label(out,value,Point(x,1170),1.08,active?warn:white,2);
    };
    panel(35,"FCW   /   Forward collision",r.fcw ? "Close lead vehicle" : r.lead.empty() ? "Searching for lead" : "Lead in view",r.fcw);
    panel(652,"LDW   /   Lane departure",r.lane.warning,r.lane.warning.find("Departing")==0);
    panel(1248,"FVCW   /   Front vehicle start",r.start,r.start=="Lead moved off");
    return out;
}
// A controlled camera-input fixture: the roadside stays fixed while the original
// lead-car patch shrinks toward the vanishing point. Only pixels enter Analyzer.
static void recordStartCheck(const std::string& path, const fs::path& video, bool raw) {
    auto source=projectRoot()/"archive/fcw";
    VideoCapture input(video.string(),CAP_FFMPEG);
    Mat original, base;
    if (!input.set(CAP_PROP_POS_FRAMES,931) || !input.read(original))
        throw std::runtime_error("Cannot read highway fixture frame 932.");
    resize(original,base,Size(1280,720),0,0,INTER_AREA);
    Analyzer analyzer((source/"cascade_fcw.xml").string());
    VideoWriter writer(path,CAP_FFMPEG,raw ? VideoWriter::fourcc('F','F','V','1') : VideoWriter::fourcc('M','J','P','G'),25,raw ? base.size() : displaySize);
    if (!writer.isOpened()) throw std::runtime_error("Cannot open start-check video.");

    const Rect region(540,359,210,133);
    const Point2f horizon(656-region.x,404-region.y);
    bool armed=false, fired=false, active=false;
    int pulses=0;
    EventLog log;
    for (int i=0;i<175;++i) {
        double t=i/25.;
        double scale=1-.23*std::clamp((t-2.5)/2.,0.,1.);
        Mat scene=base.clone(), patch;
        warpAffine(base(region),patch,getRotationMatrix2D(horizon,0,scale),region.size(),
                   INTER_LINEAR,BORDER_REPLICATE);
        patch.copyTo(scene(region));
        Result r=analyzer.process(scene,1./25);
        bool now=r.start=="Lead moved off";
        if (now && !active) { ++pulses; std::cout<<"Departure signal at "<<t<<" s.\n"; }
        if (now && t<2.5) throw std::runtime_error("Premature start alarm.");
        active=now; fired|=now;
        armed|=r.start=="Watching stopped lead";
        if (raw) writer.write(scene);
        else writer.write(render(scene,r,i,25,log,true));
    }
    if (!armed || !fired || pulses!=1) throw std::runtime_error("Pixel-input departure test failed.");
}
int main(int argc,char** argv) try {
    cv::setNumThreads(4);

    auto root=projectRoot();
    fs::path input=root/"archive/fcw/fcw_sample.avi",output,csvFile;
    if((argc==3 || argc==4) && (std::string(argv[1])=="--start-check" || std::string(argv[1])=="--start-input")) {
        recordStartCheck(argv[2],argc==4 ? fs::path(argv[3]) : input,std::string(argv[1])=="--start-input");
        return 0;
    }
    bool gui=true;
    for (int i=1;i<argc;++i) {
        std::string arg=argv[i];
        if(arg=="--self-test") { selfTest(); std::cout<<"All warning logic checks passed.\n"; return 0; }
        if(arg=="--batch") gui=false;
        else if ((arg=="--input" || arg=="--output" || arg=="--csv") && i+1<argc) {
            fs::path value=argv[++i];
            if(arg=="--input") input=value;
            if(arg=="--output") output=value;
            if(arg=="--csv") csvFile=value;
        } else throw std::runtime_error("Options: --input VIDEO --batch --output AVI --csv LOG --self-test");
    }
    VideoCapture reader(input.string(),CAP_FFMPEG);
    if (!reader.isOpened()) throw std::runtime_error("Cannot open road video with the OpenCV FFmpeg backend.");
    double fps=reader.get(CAP_PROP_FPS);
    if(!(fps>0 && fps<250)) throw std::runtime_error("Invalid input frame rate.");
    const int expected=cvRound(reader.get(CAP_PROP_FRAME_COUNT));
    Analyzer analysis((root/"archive/fcw/cascade_fcw.xml").string());
    VideoWriter writer;
    if (!output.empty() && !writer.open(output.string(),CAP_FFMPEG,VideoWriter::fourcc('M','J','P','G'),fps,displaySize))
        throw std::runtime_error("Cannot open MJPEG output.");
    std::ofstream log;
    if (!csvFile.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit); log.open(csvFile);
        log<<"frame,time_s,lead_range_m,fcw,lane_offset,ldw,host_motion,fvcw\n"<<std::fixed<<std::setprecision(3);
    }
    const char* window="Driver assistance | Space: pause / play    N: next frame    Esc: exit";
    if(gui) { namedWindow(window,WINDOW_NORMAL); resizeWindow(window,1152,720); }
    int frames=0,lead=0,close=0,lanes=0,ldw=0,starts=0;
    bool paused=false, userExit=false;
    EventLog events;
    Mat frame,resized;
    while(reader.read(frame)) {
        auto tick=getTickCount();
        resize(frame,resized,Size(1280,720),0,0,INTER_AREA);
        Result r=analysis.process(resized,1/fps);
        lead+=!r.lead.empty(); close+=r.fcw; lanes+=r.lane.valid;
        ldw+=r.lane.warning.find("Departing")==0; starts+=r.start=="Lead moved off";
        if (log.is_open()) {
            log<<frames+1<<','<<frames/fps<<',';
            if(r.distance) log<<r.distance;
            log<<','<<r.fcw<<',';
            if(r.lane.valid) log<<r.lane.offset;
            log<<','<<r.lane.warning<<','<<(r.motion==Motion::Still?"Still":r.motion==Motion::Moving?"Moving":"Unknown")<<','<<r.start<<'\n';
        }
        if (gui || writer.isOpened()) {
            Mat view=render(frame,r,frames,fps,events);
            if(writer.isOpened()) writer.write(view);
            if(gui) {
                imshow(window,view);
                int delay=std::max(1,cvRound(1000/fps-1000*(getTickCount()-tick)/getTickFrequency()));
                for (;;) {
                    int key=waitKey(paused?75:delay);
                    if(key==27 || getWindowProperty(window,WND_PROP_VISIBLE)<1) { userExit=true; break; }
                    if(key==' ') paused=!paused;
                    if(key=='n' || key=='N') { paused=true; break; }
                    if(!paused) break;
                }
            }
        }
        ++frames;
        if(userExit) break;
    }
    writer.release();
    if(log.is_open()) log.close();
    if(!frames || (!userExit && expected>0 && expected!=frames)) throw std::runtime_error("Incomplete road-video decode.");
    std::cout<<frames<<" frames at "<<fps<<" fps; lead "<<lead<<"; FCW "<<close
        <<"; valid lanes "<<lanes<<"; LDW "<<ldw<<"; FVCW "<<starts<<" frames.\n";
    return 0;
} catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
