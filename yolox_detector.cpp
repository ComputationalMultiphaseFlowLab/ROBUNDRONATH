#include "yolox_detector.h"

#include <opencv2/imgproc.hpp>
#include <cmath>
#include <cstdio>
#include <fstream>

const char* const VOC_CLASSES[21] = {
    "background", "aeroplane", "bicycle", "bird", "boat", "bottle", "bus", "car", "cat",
    "chair", "cow", "diningtable", "dog", "horse", "motorbike", "person", "pottedplant",
    "sheep", "sofa", "train", "tvmonitor"};

static const int INPUT_SIZE = 416;   // YOLOX nano/tiny input

// COCO class (0-79) -> VOC class; 0 = no VOC equivalent (ignored)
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

bool YoloxDetector::load(const std::string& model_path) {
    try {
        net_ = cv::dnn::readNetFromONNX(model_path);
    } catch (const cv::Exception&) {
        return false;
    }
    return !net_.empty();
}

std::vector<Detection> YoloxDetector::detect(const cv::Mat& frame, float threshold) {
    std::vector<Detection> result;
    if (net_.empty() || frame.empty()) return result;

    // letterbox into a square (grey padding, raw BGR 0-255, as YOLOX expects)
    const int S = INPUT_SIZE;
    float scale = std::min(S / (float)frame.cols, S / (float)frame.rows);
    cv::Mat resized, padded(S, S, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::resize(frame, resized, cv::Size(), scale, scale);
    resized.copyTo(padded(cv::Rect(0, 0, resized.cols, resized.rows)));
    net_.setInput(cv::dnn::blobFromImage(padded, 1.0, cv::Size(S, S), cv::Scalar(), false, false));
    cv::Mat out = net_.forward();   // 1 x N x 85: cx, cy, w, h (grid units), objectness, 80 classes
    cv::Mat pred(out.size[1], out.size[2], CV_32F, out.ptr<float>());

    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<int> classes;
    int row = 0;
    for (int s : {8, 16, 32}) {
        int g = S / s;
        for (int gy = 0; gy < g; gy++)
            for (int gx = 0; gx < g; gx++, row++) {
                const float* p = pred.ptr<float>(row);
                if (p[4] < threshold) continue;   // objectness alone already too low
                int best = 0;
                for (int c = 1; c < pred.cols - 5; c++)
                    if (p[5 + c] > p[5 + best]) best = c;
                float score = p[4] * p[5 + best];
                int voc = coco_to_voc(best);
                if (score < threshold || voc == 0) continue;
                // grid units -> letterbox pixels -> frame pixels
                float cx = (p[0] + gx) * s / scale, cy = (p[1] + gy) * s / scale;
                float w = std::exp(p[2]) * s / scale, h = std::exp(p[3]) * s / scale;
                boxes.push_back(cv::Rect(int(cx - w / 2), int(cy - h / 2), int(w), int(h)));
                scores.push_back(score);
                classes.push_back(voc);
            }
    }
    std::vector<int> keep;
    cv::dnn::NMSBoxes(boxes, scores, threshold, 0.45f, keep);   // highest score first
    cv::Rect whole(0, 0, frame.cols, frame.rows);
    for (int k : keep) result.push_back({classes[k], scores[k], boxes[k] & whole});
    return result;
}

void draw_detections(cv::Mat& frame, const std::vector<Detection>& detections) {
    for (const Detection& d : detections) {
        cv::rectangle(frame, d.box, cv::Scalar(0, 200, 0), 2);
        char label[48];
        snprintf(label, sizeof(label), "%s %.2f", VOC_CLASSES[d.voc], d.score);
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
        for (size_t k = 0; k < 3; k++) {
            if (k < detections.size()) {
                const cv::Rect& b = detections[k].box;
                f << detections[k].voc << "\n" << b.x << "\n" << b.y << "\n"
                  << b.x + b.width << "\n" << b.y + b.height << "\n";
            } else {
                f << "0\n0\n0\n0\n0\n";
            }
        }
    }
    return std::rename(tmp.c_str(), path.c_str()) == 0;
}
