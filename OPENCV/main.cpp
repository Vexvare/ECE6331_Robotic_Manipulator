#include <cstdio>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/imgcodecs.hpp>


int main(int argc, char** argv){
    cv::Mat frame;
    cv::Mat hsv;
    cv::Mat thresh;
    cv::Mat blurred;
    cv::Mat out;
    cv::VideoCapture cap;
    int devID = 0;
    int apiID = cv::CAP_ANY;
    cap.open(devID, apiID);
    if(!cap.isOpened()){
        printf("Error opening video stream\n");
        return 1;
    }
    for (;;){
        // wait for a new frame from camera and store it into 'frame'
        cap.read(frame);
        // check if we succeeded
        if (frame.empty()) {
            break;
        }
        cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, cv::Scalar(0, 8, 8), cv::Scalar(2, 255, 255), thresh);
        cv::GaussianBlur(thresh, blurred, cv::Size(11, 11), 2);
        cv::threshold(blurred, out, 250, 255, cv::THRESH_BINARY); 
        // show live and wait for a key with timeout long enough to show images
        // detect the contours on the binary image using CHAIN_APPROX_NONE
        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(thresh, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
        // draw contours on the original image
        cv::Mat outCopy = out.clone();
        drawContours(outCopy, contours, -1, cv::Scalar(0, 255, 0), 6);
        imshow("None approximation", outCopy);
        //imshow("Live", out);
        if (cv::waitKey(5) >= 0)
            break;
    }
    // the camera will be deinitialized automatically in VideoCapture destructor
    return 0;
}