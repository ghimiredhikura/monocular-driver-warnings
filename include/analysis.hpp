#pragma once
#ifdef DRIVER_ASSIST_HEADLESS
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/videoio.hpp>
#else
#include <opencv2/opencv.hpp>
#endif
#include <optional>
#include <string>

// Vehicle classifier search window in the calibrated 1280 x 720 image.
inline const cv::Rect vehicleSearchRegion(440,350,450,255);

struct Boundary {
    double top = 0, bottom = 0, age = 100;
    void update(std::optional<cv::Point2d> observation, double dt);
    bool recent() const { return age < .25; }
};
struct Lane {
    Boundary left, right; // x at y=422 and y=565 in the calibrated 1280x720 view
    double offset = 0;
    bool valid = false;
    std::string warning = "Unavailable";
};
class LaneTracker {
    Lane lane;
    int side = 0;
    double dwell = 0, indicatorTime = 0;
    int indicatedSide = 0;
public:
    Lane update(const cv::Mat& image, double dt);
};
enum class Motion { Unknown, Still, Moving };
class RoadMotion {
    cv::Mat previous;
    double elapsed = 0;
    Motion state = Motion::Unknown;
public:
    Motion update(const cv::Mat& gray, double dt);
    bool due(double dt) const { return previous.empty() || elapsed+dt>=0.15; }
};
class StartAlarm {
    double stopped = 0, reference = 0, receding = 0, display = 0;
    bool armed = false, notified = false;
public:
    std::string update(Motion motion, double range, bool continuous, double dt);
};
struct Result {
    Lane lane;
    cv::Rect lead;
    double distance = 0;
    bool fcw = false;
    Motion motion = Motion::Unknown;
    std::string start;
};
class Analyzer {
    cv::CascadeClassifier cascade;
    LaneTracker lanes;
    RoadMotion motion;
    StartAlarm start;
    cv::Rect previous;
    double closeTime = 0, filteredWidth = 0;
    bool closeWarning = false;
public:
    explicit Analyzer(const std::string& model);
    Result process(const cv::Mat& image, double dt);
    Result processEdge(const cv::Mat& decoded, double dt);
private:
    Result analyze(const cv::Mat& image, const cv::Mat& grayRoad, Motion host,
                   double dt, bool edgeMode);
    cv::Mat calibrated, roadGray;
    double searchAge = 1.0;
};
void selfTest();
