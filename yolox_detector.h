// YOLOX object detection (ONNX, 80 COCO classes) for ROBU's video, shared by server.exe
// and rc_remote3. Detections are reported with the 21 VOC class numbers ROBU has always
// used in object.txt (see VOC_CLASSES).
#ifndef YOLOX_DETECTOR_H
#define YOLOX_DETECTOR_H

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <string>
#include <vector>

#define YOLOX_MODEL "yolox_nano.onnx"   // yolox_tiny.onnx is a drop-in swap: slower, more accurate

struct Detection {
    int voc;          // index into VOC_CLASSES
    float score;      // 0-1
    cv::Rect box;     // in frame pixels, clipped to the frame
};

extern const char* const VOC_CLASSES[21];

class YoloxDetector {
public:
    bool load(const std::string& model_path);
    // detections above threshold, highest score first
    std::vector<Detection> detect(const cv::Mat& bgr_frame, float threshold = 0.3f);
private:
    cv::dnn::Net net_;
};

// green boxes with "class score" labels
void draw_detections(cv::Mat& frame, const std::vector<Detection>& detections);

// object.txt as ROBU expects it: three lines of 5 numbers (class, x1, y1, x2, y2) for the top
// three detections, zeros for missing ones. Written to a temporary file and renamed, so a
// reader never sees half a file.
bool write_object_txt(const std::string& path, const std::vector<Detection>& detections);

#endif
