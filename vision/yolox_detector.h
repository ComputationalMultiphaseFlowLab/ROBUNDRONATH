// YOLOX object detection (ONNX, 80 COCO classes) for ROBU's video, used by
// rc_remote3 and floor_tune. Detections are reported with the 21 VOC class numbers ROBU has always
// used in object.txt (see VOC_CLASSES).
//
// Built with USE_ORT (the Mac build, when ONNX Runtime is installed: see the Makefile), the
// model runs through ONNX Runtime on the Mac's GPU (CoreML), which leaves the CPU to the
// remote's own loop: YOLOX-tiny there takes about 8 ms a frame on an M1, less than YOLOX-nano
// on the CPU (9 ms, and all cores). Without it, OpenCV DNN runs YOLOX-nano on the CPU.
#ifndef YOLOX_DETECTOR_H
#define YOLOX_DETECTOR_H

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <memory>
#include <string>
#include <vector>

// any YOLOX ONNX file works (nano, tiny, s, m...): the input size comes from the model. On the
// CPU anything above nano is too slow for the live video (tiny 28 ms, s 110 ms on an M1).
#ifdef USE_ORT
// ROBU's own one-class Mickey detector (YOLO11n trained on ride frames; Follow Mickey uses it)
#define MICKEY_MODEL "vision/models/mickey.onnx"     // paths from the repo folder (beside the .exe)
#define YOLOX_MODEL "vision/models/yolox_tiny.onnx"   // COCO mAP 32.8 (nano: 25.8)
#else
#define YOLOX_MODEL "vision/models/yolox_nano.onnx"
#endif

struct Detection {
    int voc;          // index into VOC_CLASSES; 0 = a COCO class VOC lacks (all_classes only)
    int coco;         // index into COCO_CLASSES (0-79)
    float score;      // 0-1
    cv::Rect box;     // in frame pixels, clipped to the frame
    bool colours = false;   // the doll's colours in it (mickey_colours.h; the Mickey model's boxes in detection_worker.h)
};

extern const char* const VOC_CLASSES[21];
extern const char* const COCO_CLASSES[80];
// the detection's name: its VOC name, or its COCO one when VOC has none
const char* class_name(const Detection& d);

class YoloxDetector {
public:
    YoloxDetector();
    ~YoloxDetector();
    YoloxDetector(const YoloxDetector&) = delete;
    YoloxDetector& operator=(const YoloxDetector&) = delete;
    // also runs the model once, so the first live frame is not slowed by the GPU's warm-up
    bool load(const std::string& model_path);
    // detections above threshold, highest score first. Only the 20 VOC classes unless
    // all_classes, which also keeps the COCO ones VOC lacks (voc 0: backpack, handbag,
    // suitcase, umbrella, sports ball, cup... any obstacle for the floor camera)
    std::vector<Detection> detect(const cv::Mat& bgr_frame, float threshold = 0.3f,
                                  bool all_classes = false);
    // the same, looking only inside roi: the model sees that part magnified (a 40% wide crop:
    // 2.5x), so small, far things are found that the whole frame shrunk to the model's input
    // misses. Boxes in frame pixels; a box cut by the crop's edge inside the frame (part of
    // something bigger) is dropped.
    std::vector<Detection> detect_in(const cv::Mat& bgr_frame, cv::Rect roi, float threshold = 0.3f,
                                     bool all_classes = false);
    // "GPU (CoreML)" or "CPU (OpenCV DNN)", for the startup message
    const char* backend() const;
private:
    struct OrtRunner;                  // ONNX Runtime session (USE_ORT builds)
    cv::Mat forward(const cv::Mat& padded);   // N x 85 rows, from a size_ x size_ letterbox
    std::unique_ptr<OrtRunner> ort_;
    cv::dnn::Net net_;                 // used when ort_ is not
    int size_ = 416;                   // model input, square
    // the model is an Ultralytics YOLO (v8/11) export instead of YOLOX: RGB 0-1 input, output
    // (4 + classes) x N with no objectness. A one-class one is ROBU's own Mickey detector
    // (mickey.onnx): its boxes come out as COCO "teddy bear", which the follower looks for
    bool yolo_ = false;
};

// green boxes with "class score" labels
void draw_detections(cv::Mat& frame, const std::vector<Detection>& detections);

// object.txt as ROBU expects it: three lines of 5 numbers (class, x1, y1, x2, y2) for the top
// three VOC detections (voc 0 ones are skipped), zeros for missing ones. Written to a
// temporary file and renamed, so a reader never sees half a file.
bool write_object_txt(const std::string& path, const std::vector<Detection>& detections);

#endif
