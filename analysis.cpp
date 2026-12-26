#include "analysis.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace cv;

void Boundary::update(std::optional<Point2d> obs, double dt) {
    if (!obs) { age += dt; return; }
    double gain = recent() ? 1 - std::exp(-dt / .12) : 1;
    top += gain * (obs->x - top);
    bottom += gain * (obs->y - bottom);
    age = 0;
}

// Vote for a cluster of compatible marking segments at the near end of the ROI.
struct Candidate { double top, bottom, length; };
static std::optional<Point2d> fit(const std::vector<Candidate>& candidates, const Boundary& prior) {
    double best = 0;
    std::optional<Point2d> result;
    for (auto& seed : candidates) {
        double vote = 0, top = 0, bottom = 0;
        for (auto& c : candidates) {
            if (std::abs(c.bottom-seed.bottom)>38 || std::abs(c.top-seed.top)>32) continue;
            top += c.top*c.length; bottom += c.bottom*c.length; vote += c.length;
        }
        double score = vote;
        if (prior.recent()) score /= 1 + std::abs(seed.bottom-prior.bottom)/105;
        if (vote >= 30 && score > best) { best = score; result = Point2d(top/vote,bottom/vote); }
    }
    return result;
}
Lane LaneTracker::update(const Mat& image, double dt) {
    const Rect roi(250,422,800,144);
    Mat hsv, white, yellow, blue, paint, edges;
    cvtColor(image(roi),hsv,COLOR_BGR2HSV);
    inRange(hsv,Scalar(0,0,148),Scalar(180,70,255),white);
    inRange(hsv,Scalar(13,65,108),Scalar(39,255,255),yellow);
    inRange(hsv,Scalar(87,75,90),Scalar(118,255,255),blue);
    bitwise_or(white,yellow,paint); bitwise_or(paint,blue,paint);
    Canny(paint,edges,60,140);
    // ADAS lecture, slides 313-325: independent ROIs, polar Hough lines,
    // orientation filtering per side, and a temporally smoothed boundary.
    // Work at half resolution; report all geometry in the camera calibration space.
    Mat half;
    resize(edges,half,Size(),.5,.5,INTER_AREA);
    std::vector<Candidate> left,right;
    for (bool isRight : {false,true}) {
        int split=(656-roi.x)/2;
        Rect sideROI=isRight ? Rect(split,0,half.cols-split,half.rows) : Rect(0,0,split,half.rows);
        Mat sideEdges=half(sideROI);
        std::vector<Vec2f> lines;
        // theta in polar form is the line normal. Reject horizontals before voting.
        double minAngle=isRight ? 107 : 17, maxAngle=isRight ? 163 : 73;
        HoughLines(sideEdges,lines,1,CV_PI/180,18,0,0,minAngle*CV_PI/180,maxAngle*CV_PI/180);
        const size_t maxLines=std::min<size_t>(lines.size(),32);
        for (size_t i=0;i<maxLines;++i) {
            double rho=lines[i][0],theta=lines[i][1], slope=-std::tan(theta);
            double nearX=rho/std::cos(theta);
            double top=roi.x+2*(sideROI.x+nearX), bottom=top+143*slope;
            if (std::abs(top-18*slope-656)>80 || bottom<250 || bottom>1050) continue;
            // A vote must lie on observed paint across multiple image rows.
            int support=0;
            for (int y=0;y<sideEdges.rows;y+=2) {
                int x=cvRound(nearX+slope*y);
                if (x<1 || x>=sideEdges.cols-1) continue;
                auto row=sideEdges.ptr<uchar>(y);
                support += row[x-1] || row[x] || row[x+1];
            }
            if (support>=6) (isRight ? right:left).push_back({top,bottom,double(2*support)});
        }
    }
    lane.left.update(fit(left,lane.left),dt);
    lane.right.update(fit(right,lane.right),dt);
    double width=lane.right.bottom-lane.left.bottom;
    lane.valid=lane.left.recent() && lane.right.recent() && width>235 && width<750;
    int next = 0;
    if (lane.valid) {
        lane.offset=(2*640-lane.left.bottom-lane.right.bottom)/width;
        if (lane.offset < -.55) next=-1;
        if (lane.offset > .55) next=1;
    }
    if (side!=next) dwell=0;
    side=next; dwell+=dt;
    lane.warning=lane.valid ? "Monitoring" : "Unavailable";
    // Keep a confirmed indication readable at normal playback speed.
    indicatorTime=std::max(0.,indicatorTime-dt);
    if (!lane.valid || (side && side!=indicatedSide)) indicatorTime=0;
    if (side && dwell>=.25) { indicatedSide=side; indicatorTime=.65; }
    if (indicatorTime>0) lane.warning=indicatedSide<0 ? "Departing left" : "Departing right";
    return lane;
}
Motion RoadMotion::update(const Mat& gray, double dt) {
    elapsed+=dt;
    if (elapsed<.15 && !previous.empty()) return state;
    Mat small; resize(gray,small,Size(320,180),0,0,INTER_AREA);
    state=Motion::Unknown;
    if (!previous.empty()) {
        // Use textured peripheral regions, excluding the lead vehicle, sky and hood.
        Mat mask=Mat::zeros(small.size(),CV_8U);
        mask(Rect(8,85,70,53)).setTo(255); mask(Rect(242,85,70,53)).setTo(255);
        std::vector<Point2f> before,after;
        goodFeaturesToTrack(previous,before,80,.015,5,mask);
        if (before.size()>=12) {
            std::vector<uchar> ok; std::vector<float> err, speed;
            calcOpticalFlowPyrLK(previous,small,before,after,ok,err);
            for (size_t i=0;i<ok.size();++i) if(ok[i] && err[i]<25)
                speed.push_back(float(norm(after[i]-before[i])/elapsed));
            if(speed.size()>=12) {
                auto mid=speed.begin()+speed.size()/2;
                std::nth_element(speed.begin(),mid,speed.end());
                if (*mid<2.4) state=Motion::Still;
                if (*mid>4.5) state=Motion::Moving;
            }
        }
    }
    previous=small; elapsed=0; return state;
}
std::string StartAlarm::update(Motion m,double range,bool continuous,double dt) {
    display=std::max(0.,display-dt);
    if (m!=Motion::Still || !continuous || range<=0) {
        armed=false; notified=false; reference=stopped=receding=display=0;
        return m==Motion::Moving ? "Host moving" : "Standby";
    }
    if (display>0) return "Lead moved off";
    // One notification per queued stop. A continuing departure must not rearm.
    if (notified) return "Lead departing";
    if (!armed) {
        if (reference==0 || std::abs(range-reference)>.65) { reference=range; stopped=0; }
        if (range<14) stopped+=dt; else stopped=0;
        if (stopped>=1.2) armed=true;
    } else {
        if (range>reference+std::max(1.4,.17*reference)) receding+=dt; else receding=0;
        if (receding>=.3) {
            display=1.5; armed=false; notified=true; stopped=receding=reference=0; return "Lead moved off";
        }
    }
    return armed ? "Watching stopped lead" : "Standby";
}
Analyzer::Analyzer(const std::string& model) {
    if (!cascade.load(model)) throw std::runtime_error("Cannot load recovered vehicle cascade.");
}
Result Analyzer::process(const Mat& image,double dt) {
    Mat gray;
    cvtColor(image,gray,COLOR_BGR2GRAY);
    return analyze(image,gray(vehicleSearchRegion),motion.update(gray,dt),dt,false);
}

Result Analyzer::processEdge(const Mat& decoded,double dt) {
    // Align the crop to multiples of four to preserve sampling phase on 1080p
    // and 960x540 footage. Fall back to the reference resize for other shapes.
    const Rect crop(248,348,804,260);
    calibrated.create(720,1280,CV_8UC3);
    const auto aligned=[](int x,int src,int dst){return (x*int64_t(src))%dst==0;};
    bool exactCrop=aligned(crop.x,decoded.cols,1280) && aligned(crop.width,decoded.cols,1280)
        && aligned(crop.y,decoded.rows,720) && aligned(crop.height,decoded.rows,720);
    // On a motion-update frame, use the full reference path so the host-state
    // and departure tests see exactly the same pixels as in the desktop build.
    Motion host;
    if (motion.due(dt) || !exactCrop) {
        resize(decoded,calibrated,calibrated.size(),0,0,INTER_AREA);
        Mat gray;
        cvtColor(calibrated,gray,COLOR_BGR2GRAY);
        host=motion.update(gray,dt);
        gray(vehicleSearchRegion).copyTo(roadGray);
    } else {
        Rect source(crop.x*decoded.cols/1280,crop.y*decoded.rows/720,
                    crop.width*decoded.cols/1280,crop.height*decoded.rows/720);
        Mat dest=calibrated(crop);
        resize(decoded(source),dest,crop.size(),0,0,INTER_AREA);
        cvtColor(calibrated(vehicleSearchRegion),roadGray,COLOR_BGR2GRAY);
        host=motion.update(Mat(),dt); // cached state between scheduled flow updates
    }
    return analyze(calibrated,roadGray,host,dt,true);
}

Result Analyzer::analyze(const Mat& image,const Mat& grayRoad,Motion host,double dt,bool edgeMode) {
    Result r;
    r.lane=lanes.update(image,dt);
    r.motion=host;
    const Rect& roi=vehicleSearchRegion;
    std::vector<Rect> boxes;
    searchAge+=dt;
    // Refresh all scales at least every 0.12 source seconds. Between refreshes
    // re-detect the lead at neighbouring scales; never reuse a stale box.
    if (!edgeMode || searchAge>=.12) {
        cascade.detectMultiScale(grayRoad,boxes,1.2,4);
        searchAge=0;
    } else if (!previous.empty()) {
        int lo=cvFloor(.70*previous.width),hi=cvCeil(1.40*previous.width);
        cascade.detectMultiScale(grayRoad,boxes,1.2,4,0,Size(lo,1),Size(hi,roi.height));
    }
    // Preserve the fixed-camera acceptance region and width calibration of the recovered FCW.
    const std::vector<Point2f> corridor{{369,610},{656,404},{996,610}};
    for (auto b:boxes) {
        b+=roi.tl();
        if (b.width<=r.lead.width) continue;
        // Exclude a lead clearly outside both measured lane edges. Use the
        // lecture triangle alone for far targets or while markings are lost.
        const double foot=b.y+b.height;
        if (r.lane.valid && foot>=440 && foot<=590) {
            double t=(foot-422)/143;
            double l=(1-t)*r.lane.left.top+t*r.lane.left.bottom;
            double h=(1-t)*r.lane.right.top+t*r.lane.right.bottom;
            double center=b.x+b.width*.5;
            if (center<l-.12*b.width || center>h+.12*b.width) continue;
        }
        const float x=float(b.x),y=float(b.y),right=x+b.width,bottom=y+b.height;
        std::vector<Point2f> corners{{x,y},{right,y},{right,bottom},{x,bottom}}, overlap;
        if (intersectConvexConvex(corridor,corners,overlap)>.15*b.area()) r.lead=b;
    }
    double iou=previous.empty() || r.lead.empty() ? 0. :
        double((previous&r.lead).area())/(previous.area()+r.lead.area()-(previous&r.lead).area());
    bool continuous=iou>.35;
    if (!continuous) { closeTime=0; closeWarning=false; }
    if (!r.lead.empty()) {
        double gain=continuous ? 1-std::exp(-dt/.1) : 1;
        filteredWidth+=gain*(r.lead.width-filteredWidth);
        r.distance=3466*std::pow(filteredWidth,-1.381);
    }
    closeTime=r.distance>0 && r.distance<8 ? closeTime+dt : 0;
    if (closeTime>=.15) closeWarning=true;
    if (r.distance>=8.5 || r.lead.empty()) closeWarning=false;
    r.fcw=closeWarning;
    r.start=start.update(r.motion,r.distance,continuous,dt);
    previous=r.lead;
    return r;
}
void selfTest() {
    auto check=[](bool ok,const char* msg){ if (!ok) throw std::runtime_error(msg); };
    for (int shift : {-125,0,125}) {
        Mat frame(720,1280,CV_8UC3,Scalar::all(65));
        for (int s : {-1,1})
            line(frame,Point(640+8*s,422),Point(640+shift+195*s,565),Scalar::all(240),5);
        LaneTracker tracker; Lane l;
        for (int i=0;i<18;++i) l=tracker.update(frame,1./30);
        if (!l.valid || l.warning!=(shift<0 ? "Departing right" : shift>0 ? "Departing left" : "Monitoring"))
            throw std::runtime_error(format("Lane check at shift %d: %s, edges %.1f / %.1f, offset %.2f",shift,l.warning.c_str(),l.left.bottom,l.right.bottom,l.offset));
        frame.setTo(Scalar::all(65));
        for (int i=0;i<12;++i) l=tracker.update(frame,1./30);
        check(!l.valid && l.warning=="Unavailable","Missing markings must suppress warnings");
    }
    for (Motion m:{Motion::Still,Motion::Moving,Motion::Unknown}) {
        StartAlarm alarm; bool fired=false;
        for (int i=0;i<70;++i) fired |= alarm.update(m,i<45 ? 8.:11.,true,1./30)=="Lead moved off";
        check(fired==(m==Motion::Still),"Lead start motion gate failed");
    }
    StartAlarm queue;
    int risingEdges=0;
    bool active=false;
    for (int i=0;i<330;++i) {
        // Wait at light, brief range jitter, departure, then continued recession.
        double range=i<55 ? 8.+.12*std::sin(i) : std::min(14.,8.+.06*(i-55));
        bool next=queue.update(Motion::Still,range,true,1./30)=="Lead moved off";
        if (next && !active) ++risingEdges;
        active=next;
    }
    check(risingEdges==1,"One departure should produce exactly one notification");
    StartAlarm lost;
    for(int i=0;i<45;++i) lost.update(Motion::Still,8,true,1./30);
    lost.update(Motion::Still,0,false,1./30);
    for(int i=0;i<20;++i) check(lost.update(Motion::Still,11,true,1./30)!="Lead moved off","Lost target must disarm");
}
