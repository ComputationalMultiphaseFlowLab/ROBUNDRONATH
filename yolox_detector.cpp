#include "yolox_detector.h"

#include <opencv2/imgproc.hpp>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sys/stat.h>

#ifdef USE_ORT
#include <onnxruntime_cxx_api.h>
#include <unordered_map>
#endif

const char* const VOC_CLASSES[21] = {
    "background", "aeroplane", "bicycle", "bird", "boat", "bottle", "bus", "car", "cat",
    "chair", "cow", "diningtable", "dog", "horse", "motorbike", "person", "pottedplant",
    "sheep", "sofa", "train", "tvmonitor"};

const char* const COCO_CLASSES[80] = {
    "person", "bicycle", "car", "motorbike", "aeroplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog",
    "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella",
    "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle",
    "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "sofa", "pottedplant",
    "bed", "diningtable", "toilet", "tvmonitor", "laptop", "mouse", "remote", "keyboard",
    "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase",
    "scissors", "teddy bear", "hair drier", "toothbrush"};

const char* class_name(const Detection& d) {
    if (d.voc > 0 && d.voc < 21) return VOC_CLASSES[d.voc];
    return d.coco >= 0 && d.coco < 80 ? COCO_CLASSES[d.coco] : "?";
}

// COCO class (0-79) -> VOC class; 0 = no VOC equivalent
static int coco_to_voc(int c) {
    switch (c) {
    case 0: return 15;  case 1: return 2;   case 2: return 7;   case 3: return 14;
    case 4: return 1;   case 5: return 6;   case 6: return 19;  case 8: return 4;
    case 14: return 3;  case 15: return 8;  case 16: return 12; case 17: return 13;
    case 18: return 17; case 19: return 10; case 39: return 5;  case 56: return 9;
    case 57: return 18; case 58: return 16; case 60: return 11; case 62: return 20;
    default: return 0;
    }
}

#ifdef USE_ORT
struct YoloxDetector::OrtRunner {
    Ort::Env env{ORT_LOGGING_LEVEL_ERROR, "yolox"};
    Ort::Session session{nullptr};
    std::string in_name, out_name;
};
#else
struct YoloxDetector::OrtRunner {};
#endif

YoloxDetector::YoloxDetector() = default;
YoloxDetector::~YoloxDetector() = default;

const char* YoloxDetector::backend() const {
    return ort_ ? "GPU (CoreML)" : "CPU (OpenCV DNN)";
}

bool YoloxDetector::load(const std::string& model_path) {
    ort_.reset();
    net_ = cv::dnn::Net();
#ifdef USE_ORT
    try {
        auto r = std::make_unique<OrtRunner>();
        Ort::SessionOptions so;
        so.SetIntraOpNumThreads(1);   // whatever CoreML cannot run stays on one CPU core
        // GPU, not the Neural Engine: on an M1 the Neural Engine is 3 times slower for YOLOX.
        // The compiled model is cached, so later starts skip CoreML's compile. ONNX Runtime finds
        // the cached copy by the model's path, not its contents: a model replaced under the same
        // name would run the old one. So each model's contents get their own cache folder.
        std::unordered_map<std::string, std::string> opts = {
            {"MLComputeUnits", "CPUAndGPU"}, {"ModelFormat", "MLProgram"}};
        std::ifstream model_file(model_path, std::ios::binary);
        if (const char* home = std::getenv("HOME"); home && model_file) {
            unsigned long long h = 1469598103934665603ULL;   // FNV-1a over the model's bytes
            char buf[1 << 16];
            while (model_file.read(buf, sizeof(buf)) || model_file.gcount() > 0)
                for (std::streamsize i = 0; i < model_file.gcount(); i++) h = (h ^ (unsigned char)buf[i]) * 1099511628211ULL;
            std::string base = std::string(home) + "/Library/Caches/robu_yolox";
            std::string cache = base + "/" + std::to_string(h);
            struct stat st;
            mkdir(base.c_str(), 0755);
            if (mkdir(cache.c_str(), 0755) == 0 || (stat(cache.c_str(), &st) == 0 && S_ISDIR(st.st_mode)))
                opts["ModelCacheDirectory"] = cache;
        }
        so.AppendExecutionProvider("CoreML", opts);
        r->session = Ort::Session(r->env, model_path.c_str(), so);
        Ort::AllocatorWithDefaultOptions alloc;
        r->in_name = r->session.GetInputNameAllocated(0, alloc).get();
        r->out_name = r->session.GetOutputNameAllocated(0, alloc).get();
        std::vector<int64_t> shape = r->session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        size_ = shape.size() == 4 && shape[2] > 0 ? (int)shape[2] : 416;
        std::vector<int64_t> out = r->session.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        yolo_ = out.size() == 3 && out[1] > 4 && out[1] < out[2];   // (4 + classes) x N
        ort_ = std::move(r);
        // warm-up: the first runs on the GPU are slow
        cv::Mat grey(size_, size_, CV_8UC3, cv::Scalar(114, 114, 114));
        for (int i = 0; i < 3; i++) forward(grey);
        return true;
    } catch (const std::exception& e) {
        fprintf(stderr, "YOLOX: ONNX Runtime cannot run %s (%s): trying OpenCV DNN on the CPU\n",
                model_path.c_str(), e.what());
        ort_.reset();
    }
#endif
    // the ONNX file's input is fixed: the official files take 416 for nano/tiny, 640 for the rest
    std::string file = model_path.substr(model_path.find_last_of('/') + 1);
    size_ = file.find("nano") != std::string::npos || file.find("tiny") != std::string::npos ? 416 : 640;
    try {
        net_ = cv::dnn::readNetFromONNX(model_path);
        if (net_.empty()) return false;
        cv::Mat grey(size_, size_, CV_8UC3, cv::Scalar(114, 114, 114));
        cv::Mat o = forward(grey);   // the output's layout tells YOLOX from YOLO
        yolo_ = o.rows > 4 && o.rows < o.cols;
        if (yolo_) {   // the file's input size: probe again at 640 when 416 was wrong
            int cells = 0;
            for (int st : {8, 16, 32}) cells += (size_ / st) * (size_ / st);
            if (o.cols != cells) size_ = 640;
        }
    } catch (const cv::Exception&) {
        return false;
    }
    return true;
}

cv::Mat YoloxDetector::forward(const cv::Mat& padded) {
    // raw BGR 0-255, NCHW, as YOLOX expects; RGB 0-1 for YOLO
    cv::Mat blob = cv::dnn::blobFromImage(padded, yolo_ ? 1 / 255.0 : 1.0, cv::Size(size_, size_), cv::Scalar(),
                                          yolo_, false);
#ifdef USE_ORT
    if (ort_) {
        int64_t in_shape[4] = {1, 3, size_, size_};
        Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        Ort::Value in = Ort::Value::CreateTensor<float>(mem, blob.ptr<float>(), blob.total(), in_shape, 4);
        const char* in_names[] = {ort_->in_name.c_str()};
        const char* out_names[] = {ort_->out_name.c_str()};
        std::vector<Ort::Value> out = ort_->session.Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, 1);
        std::vector<int64_t> s = out[0].GetTensorTypeAndShapeInfo().GetShape();   // 1 x N x 85
        return cv::Mat((int)s[1], (int)s[2], CV_32F, out[0].GetTensorMutableData<float>()).clone();
    }
#endif
    net_.setInput(blob);
    cv::Mat out = net_.forward();   // 1 x N x 85
    return cv::Mat(out.size[1], out.size[2], CV_32F, out.ptr<float>()).clone();
}

std::vector<Detection> YoloxDetector::detect(const cv::Mat& frame, float threshold, bool all_classes) {
    std::vector<Detection> result;
    if ((!ort_ && net_.empty()) || frame.empty()) return result;

    // letterbox into a square (grey padding)
    const int S = size_;
    float scale = std::min(S / (float)frame.cols, S / (float)frame.rows);
    cv::Mat resized, padded(S, S, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::resize(frame, resized, cv::Size(), scale, scale);
    resized.copyTo(padded(cv::Rect(0, 0, resized.cols, resized.rows)));
    cv::Mat pred;   // N x 85: cx, cy, w, h (grid units), objectness, 80 classes
    try {
        pred = forward(padded);
    } catch (const std::exception& e) {
        fprintf(stderr, "YOLOX: %s\n", e.what());
        return result;
    }
    int cells = 0;
    for (int s : {8, 16, 32}) cells += (S / s) * (S / s);
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<int> classes;
    if (yolo_) {   // (4 + classes) x cells: cx, cy, w, h in input pixels, then each class's score
        if (pred.cols != cells || pred.rows < 5) return result;
        int nc = pred.rows - 4;
        for (int i = 0; i < cells; i++) {
            int best = 0;
            for (int c = 1; c < nc; c++)
                if (pred.at<float>(4 + c, i) > pred.at<float>(4 + best, i)) best = c;
            float score = pred.at<float>(4 + best, i);
            if (score < threshold) continue;
            float cx = pred.at<float>(0, i) / scale, cy = pred.at<float>(1, i) / scale;
            float w = pred.at<float>(2, i) / scale, h = pred.at<float>(3, i) / scale;
            int coco = nc == 1 ? 77 : best;   // ROBU's one-class Mickey detector: a "teddy bear"
            if (!all_classes && coco_to_voc(coco) == 0 && nc != 1) continue;
            boxes.push_back(cv::Rect(int(cx - w / 2), int(cy - h / 2), int(w), int(h)));
            scores.push_back(score);
            classes.push_back(coco);
        }
    }
    if (!yolo_ && (pred.rows != cells || pred.cols != 85)) return result;   // not a YOLOX model
    int row = 0;
    for (int s : {8, 16, 32}) {
        if (yolo_) break;
        int g = S / s;
        for (int gy = 0; gy < g; gy++)
            for (int gx = 0; gx < g; gx++, row++) {
                const float* p = pred.ptr<float>(row);
                if (p[4] < threshold) continue;   // objectness alone already too low
                int best = 0;
                for (int c = 1; c < pred.cols - 5; c++)
                    if (p[5 + c] > p[5 + best]) best = c;
                float score = p[4] * p[5 + best];
                if (score < threshold || (!all_classes && coco_to_voc(best) == 0)) continue;
                // grid units -> letterbox pixels -> frame pixels
                float cx = (p[0] + gx) * s / scale, cy = (p[1] + gy) * s / scale;
                float w = std::exp(p[2]) * s / scale, h = std::exp(p[3]) * s / scale;
                boxes.push_back(cv::Rect(int(cx - w / 2), int(cy - h / 2), int(w), int(h)));
                scores.push_back(score);
                classes.push_back(best);
            }
    }
    std::vector<int> keep;
    cv::dnn::NMSBoxes(boxes, scores, threshold, 0.45f, keep);   // highest score first
    cv::Rect whole(0, 0, frame.cols, frame.rows);
    for (int k : keep) result.push_back({coco_to_voc(classes[k]), classes[k], scores[k], boxes[k] & whole});
    return result;
}

std::vector<Detection> YoloxDetector::detect_in(const cv::Mat& frame, cv::Rect roi, float threshold,
                                               bool all_classes) {
    roi &= cv::Rect(0, 0, frame.cols, frame.rows);
    std::vector<Detection> result;
    if (roi.width < 16 || roi.height < 16) return result;
    const int M = 2;   // a box this close to an inner crop edge is cut by it
    for (Detection d : detect(frame(roi), threshold, all_classes)) {
        if ((roi.x > 0 && d.box.x <= M) || (roi.y > 0 && d.box.y <= M) ||
            (roi.x + roi.width < frame.cols && d.box.x + d.box.width >= roi.width - M) ||
            (roi.y + roi.height < frame.rows && d.box.y + d.box.height >= roi.height - M)) continue;
        d.box += roi.tl();
        result.push_back(d);
    }
    return result;
}

void draw_detections(cv::Mat& frame, const std::vector<Detection>& detections) {
    for (const Detection& d : detections) {
        cv::rectangle(frame, d.box, cv::Scalar(0, 200, 0), 2);
        char label[48];
        snprintf(label, sizeof(label), "%s %.2f", class_name(d), d.score);
        int base = 0;
        cv::Size ts = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &base);
        int y = std::max(d.box.y, ts.height + 4);
        cv::rectangle(frame, cv::Rect(d.box.x, y - ts.height - 4, ts.width + 4, ts.height + 4),
                      cv::Scalar(0, 200, 0), cv::FILLED);
        cv::putText(frame, label, cv::Point(d.box.x + 2, y - 3), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    }
}

bool write_object_txt(const std::string& path, const std::vector<Detection>& detections) {
    std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp);
        if (!f) return false;
        int written = 0;
        for (const Detection& d : detections) {
            if (written == 3) break;
            if (d.voc == 0) continue;   // ROBU knows only the VOC classes
            const cv::Rect& b = d.box;
            f << d.voc << "\n" << b.x << "\n" << b.y << "\n" << b.x + b.width << "\n"
              << b.y + b.height << "\n";
            written++;
        }
        for (; written < 3; written++) f << "0\n0\n0\n0\n0\n";
    }
    return std::rename(tmp.c_str(), path.c_str()) == 0;
}
