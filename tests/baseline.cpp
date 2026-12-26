
#include <iostream>
#include "opencv2\opencv.hpp"

#include <algorithm>
using namespace cv;
using namespace std;

// helper functions
bool is_vehicle_in_lane(cv::Rect &rVehicle, cv::Point pt1, cv::Point pt2, cv::Point pt3);
bool is_point_inside_triangle(cv::Point s, cv::Point a, cv::Point b, cv::Point c);

typedef struct _tagFcwResult {
	cv::Rect rect;
	float distance;
} FcwResult;

int main()
{
	// read video file
	FILE* input = _popen("ffmpeg.exe -v error -i fcw_sample.avi -vf scale=1280:720 -f rawvideo -pix_fmt bgr24 -", "rb");


	// read cascade detector
	CascadeClassifier cascade_fcw;
	cascade_fcw.load("cascade_fcw.xml");

	cv::Mat frame;
	cv::Mat frameGray;

	// fcw roi
	cv::Rect roi(440, 350, 450, 255);

	// lane points
	cv::Point ptLeft(369, 610);
	cv::Point ptRight(996, 610);
	cv::Point ptTop(656, 404);

	int frames=0, detected=0, warnings=0;
 if(!input || cascade_fcw.empty()) return 2;
 while (true)
	{
		frame.create(720,1280,CV_8UC3); if(fread(frame.data,1,frame.total()*3,input)!=frame.total()*3) break;
		if (frame.empty()) break;

		// resize to 1280x720
		cv::resize(frame, frame, cv::Size(1280, 720));
		// grayscale
		cv::cvtColor(frame, frameGray, COLOR_BGR2GRAY);
		// min and max size objects
		cv::Size minSize(25, 25);
		cv::Size maxSize(roi.width, roi.height);
		// store detections
		std::vector<Rect> locations;
		std::vector<Rect> filtered_locations;

		// vehicle detection
		cascade_fcw.detectMultiScale(frameGray(roi), locations,
			1.2, 4, 0 | 0);
		// shift roi
		for (size_t i = 0; i < locations.size(); ++i) {
			locations[i].x += roi.x;
			locations[i].y += roi.y;
		}

		// filter the smaller detections inside big detections
		for (size_t i = 0; i < locations.size(); i++) {
			Rect r = locations[i];
			size_t j;
			// Do not add small detections inside a bigger detection.
			for (j = 0; j < locations.size(); j++)
				if (j != i && (r & locations[j]) == r)
					break;

			if (j == locations.size())
				filtered_locations.push_back(r);
		}

		// result storing in struct
		std::vector<FcwResult> fcw_result;

		// filter non front vehicle and estimate distance to front vehicle
		for (size_t i = 0; i < filtered_locations.size(); i++)
		{
			// check if vehicle is inside lane, if not filter out
			bool isinlane = is_vehicle_in_lane(filtered_locations[i], ptLeft,
				ptRight, ptTop);
			if (!isinlane) continue;

			// calculate distance to front vehicle
			FcwResult m_fcw;
			m_fcw.rect = filtered_locations[i];
			float vehicle_width = m_fcw.rect.width;

			// approximate distance estimation function according to width
			m_fcw.distance = 3466 * std::pow(vehicle_width, -1.381);

			// store final results
			fcw_result.push_back(m_fcw);
		}

		// warning logic according to vehicle distance
		for (size_t i = 0; i < fcw_result.size(); i++)
		{
			// draw vehicle rect
			if(fcw_result[i].distance < 8) { // below 8 meter, so draw red box
				cv::rectangle(frame, fcw_result[i].rect, cv::Scalar(0, 0, 255), 2);
			} else { // above 7 meter, so draw green box
				cv::rectangle(frame, fcw_result[i].rect, cv::Scalar(0, 255, 0), 2);
			}

			// draw distance above the box
			int baseline;
			std::string str_dist = format("dist: %0.2lf", fcw_result[i].distance);
			Size labelSize = getTextSize(str_dist, FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
			int top = max(fcw_result[i].rect.y-6, labelSize.height);
			int left = fcw_result[i].rect.x;
			rectangle(frame, Point(left, top - labelSize.height), Point(left + labelSize.width, top + baseline), Scalar::all(255), FILLED);
			putText(frame, str_dist, cv::Point(left, top), FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar());
		}


		// draw ROI (Region of Interest)
		cv::rectangle(frame, roi, cv::Scalar(255, 0, 0), 2);
		// draw static lane
		cv::line(frame, ptLeft, ptTop, cv::Scalar(0, 255, 0), 1);
		cv::line(frame, ptRight, ptTop, cv::Scalar(0, 255, 0), 1);

		++frames;
        detected += !fcw_result.empty();
        warnings += std::any_of(fcw_result.begin(), fcw_result.end(), [](const FcwResult& r){return r.distance < 8;});



	}

	if(_pclose(input)!=0) return 3; std::cout << frames << " decoded frames, " << detected << " with in-lane detections, " << warnings << " with distance below threshold" << std::endl; return frames==0;
}

// check if vehicle is inside/outside given lane
bool is_vehicle_in_lane(cv::Rect &rVehicle, cv::Point pt1, cv::Point pt2, cv::Point pt3)
{
	int thresh_percent = 15;
	bool result_flag = false;
	int i, j, count = 0;
	int area = (rVehicle.width*rVehicle.height);
	for (i = rVehicle.y + rVehicle.height; i > rVehicle.y; i --)
		for (j = rVehicle.x; j < rVehicle.x + rVehicle.width; j ++)
		{
			cv::Point s = cv::Point(j, i);
			bool check = is_point_inside_triangle(s, pt1, pt2, pt3);
			if (check) count++;
			if (((count * 100) / area) > thresh_percent) {
				result_flag = true; break;
			}
		}
	return result_flag;
}

// check if point is inside/outside triangle
// https://stackoverflow.com/questions/2049582/how-to-determine-if-a-point-is-in-a-2d-triangle
bool is_point_inside_triangle(cv::Point s, cv::Point a, cv::Point b, cv::Point c)
{
	int as_x = s.x - a.x;
	int as_y = s.y - a.y;
	bool s_ab = (b.x - a.x)*as_y - (b.y - a.y)*as_x > 0;
	if ((c.x - a.x)*as_y - (c.y - a.y)*as_x > 0 == s_ab) return false;
	if ((c.x - b.x)*(s.y - b.y) - (c.y - b.y)*(s.x - b.x) > 0 != s_ab) return false;
	return true;
}
