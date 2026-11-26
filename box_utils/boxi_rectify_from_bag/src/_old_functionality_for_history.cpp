#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>

#include <sensor_msgs/Image.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/CameraInfo.h>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <string>
#include <vector>
#include <iostream>
#include <cmath>
#include <limits>

// ===== ANSI colors =====
static const char* ANSI_ORANGE = "\033[38;5;208m";
static const char* ANSI_RESET  = "\033[0m";

// ===== Feature flags =====
static const bool ENABLE_LINE_DETECTION = false;  // set to false to disable line overlay

// If true, keep original intrinsics for rectification (no getOptimalNewCameraMatrix).
// This yields the same K before/after rectification and may produce black borders.
static const bool KEEP_ORIGINAL_INTRINSICS_FOR_RECTIFICATION = false;

// If true, use fixed ZED2i FHD rectified intrinsics for the final image
// (fx=fy=1052.814087, cx=956.342041, cy=553.955444, D=0, R=I, P=[K|0]).
static const bool FORCE_RECTIFIED_INTRINSICS_TO_ZED2I_FHD = true;

// OpenCV rational_polynomial model parameters
// Radial: k1..k6, tangential: p1,p2
// Distortion vector D = [k1, k2, p1, p2, k3, k4, k5, k6].
struct RationalPolynomialModel {
    double fx, fy, cx, cy;
    double k1, k2, k3, k4, k5, k6;
    double p1, p2;
};

// Choose model based on RGB image topic name
static bool getCustomRationalModelForTopic(const std::string& image_topic,
                                           RationalPolynomialModel& model) {
    // LEFT (FHD intrinsics + LEFT_DISTO rational distortion)
    if (image_topic.find("left") != std::string::npos ||
        image_topic.find("LEFT") != std::string::npos) {
        model.fx = 1071.59;
        model.fy = 1071.52;
        model.cx = 955.79;
        model.cy = 552.776;

        // [LEFT_DISTO] rational_polynomial coefficients
        model.k1 = -0.684597;
        model.k2 =  1.96757;
        model.k3 =  0.17895;
        model.k4 = -0.581677;
        model.k5 =  1.82332;
        model.k6 =  0.333616;
        model.p1 =  0.000330389;
        model.p2 = -8.26626e-05;
        return true;
    }

    // RIGHT (FHD intrinsics + RIGHT_DISTO rational distortion)
    if (image_topic.find("right") != std::string::npos ||
        image_topic.find("RIGHT") != std::string::npos) {
        model.fx = 1070.79;
        model.fy = 1071.06;
        model.cx = 956.55;
        model.cy = 552.334;

        // [RIGHT_DISTO] rational_polynomial coefficients
        model.k1 = -1.6144;
        model.k2 =  2.97561;
        model.k3 =  0.0467966;
        model.k4 = -1.52898;
        model.k5 =  2.82405;
        model.k6 =  0.219175;
        model.p1 = -1.18427e-05;
        model.p2 = -9.7967e-05;
        return true;
    }

    return false;
}


// Build K, D, R, P from OpenCV rational_polynomial model
static void rationalModelToCalibration(const RationalPolynomialModel& m,
                                       cv::Mat& K,
                                       cv::Mat& D,
                                       cv::Mat& R,
                                       cv::Mat& P) {
    // Intrinsic matrix K
    K = cv::Mat::eye(3, 3, CV_64F);
    K.at<double>(0, 0) = m.fx;
    K.at<double>(1, 1) = m.fy;
    K.at<double>(0, 2) = m.cx;
    K.at<double>(1, 2) = m.cy;

    // Distortion: OpenCV rational_polynomial ordering
    // D = [k1, k2, p1, p2, k3, k4, k5, k6]
    D = cv::Mat::zeros(1, 8, CV_64F);
    D.at<double>(0, 0) = m.k1;
    D.at<double>(0, 1) = m.k2;
    D.at<double>(0, 2) = m.p1;
    D.at<double>(0, 3) = m.p2;
    D.at<double>(0, 4) = m.k3;
    D.at<double>(0, 5) = m.k4;
    D.at<double>(0, 6) = m.k5;
    D.at<double>(0, 7) = m.k6;

    // Rectification (identity here)
    R = cv::Mat::eye(3, 3, CV_64F);

    // Projection matrix P = [K | 0]
    P = cv::Mat::zeros(3, 4, CV_64F);
    K.copyTo(P(cv::Rect(0, 0, 3, 3)));
}

// CameraInfo -> K, D, R, P (used when a CameraInfo topic is provided)
static void cameraInfoToCalibration(const sensor_msgs::CameraInfo& info,
                                    cv::Mat& K,
                                    cv::Mat& D,
                                    cv::Mat& R,
                                    cv::Mat& P) {
    // Intrinsic matrix K (3x3)
    K = cv::Mat::zeros(3, 3, CV_64F);
    for (int i = 0; i < 9; ++i) {
        K.at<double>(i / 3, i % 3) = info.K[i];
    }

    // Distortion coefficients D (1xN)
    D = cv::Mat::zeros(1, static_cast<int>(info.D.size()), CV_64F);
    for (size_t i = 0; i < info.D.size(); ++i) {
        D.at<double>(0, static_cast<int>(i)) = info.D[i];
    }

    // Rectification matrix R (3x3)
    R = cv::Mat::zeros(3, 3, CV_64F);
    for (int i = 0; i < 9; ++i) {
        R.at<double>(i / 3, i % 3) = info.R[i];
    }

    // Projection matrix P (3x4)
    P = cv::Mat::zeros(3, 4, CV_64F);
    for (int i = 0; i < 12; ++i) {
        P.at<double>(i / 4, i % 4) = info.P[i];
    }
}

// Small helper to print intrinsics
static void printIntrinsics(const cv::Mat& K, const std::string& label) {
    std::cout << ANSI_ORANGE;
    if (K.empty() || K.rows != 3 || K.cols != 3) {
        std::cout << label << ": K is empty or not 3x3\n" << ANSI_RESET;
        return;
    }

    double fx = K.at<double>(0, 0);
    double fy = K.at<double>(1, 1);
    double cx = K.at<double>(0, 2);
    double cy = K.at<double>(1, 2);

    std::cout << label << " K =\n" << K << "\n";
    std::cout << label << " fx = " << fx
              << ", fy = " << fy
              << ", cx = " << cx
              << ", cy = " << cy << "\n";
    std::cout << ANSI_RESET;
}

// helper to print distortion vector D
static void printDistortion(const cv::Mat& D, const std::string& label) {
    std::cout << ANSI_ORANGE;
    if (D.empty() || D.rows != 1) {
        std::cout << label << ": D is empty or not 1xN\n" << ANSI_RESET;
        return;
    }
    std::cout << label << " D = [";
    for (int i = 0; i < D.cols; ++i) {
        double v = D.at<double>(0, i);
        std::cout << v;
        if (i + 1 < D.cols) std::cout << ", ";
    }
    std::cout << "]\n";
    std::cout << ANSI_RESET;
}

// helper to print projection matrix P
static void printProjection(const cv::Mat& P, const std::string& label) {
    std::cout << ANSI_ORANGE;
    if (P.empty() || P.rows != 3 || P.cols != 4) {
        std::cout << label << ": P is empty or not 3x4\n" << ANSI_RESET;
        return;
    }

    double fx = P.at<double>(0, 0);
    double fy = P.at<double>(1, 1);
    double cx = P.at<double>(0, 2);
    double cy = P.at<double>(1, 2);
    double Tx = P.at<double>(0, 3);

    std::cout << label << " P =\n" << P << "\n";
    std::cout << label << " fx' = " << fx
              << ", fy' = " << fy
              << ", cx' = " << cx
              << ", cy' = " << cy
              << ", Tx = " << Tx << "\n";
    std::cout << ANSI_RESET;
}

// helper to print full CameraInfo in orange (RGB only)
static void printCameraInfoMsg(const sensor_msgs::CameraInfo& info,
                               const std::string& label) {
    std::cout << ANSI_ORANGE;
    std::cout << label << ":\n";
    std::cout << "  width=" << info.width << ", height=" << info.height << "\n";
    std::cout << "  distortion_model=" << info.distortion_model << "\n";

    std::cout << "  K (raw) = [";
    for (int i = 0; i < 9; ++i) {
        std::cout << info.K[i];
        if (i + 1 < 9) std::cout << ", ";
    }
    std::cout << "]\n";

    std::cout << "  D (raw) = [";
    for (size_t i = 0; i < info.D.size(); ++i) {
        std::cout << info.D[i];
        if (i + 1 < info.D.size()) std::cout << ", ";
    }
    std::cout << "]\n";

    std::cout << "  R (raw) = [";
    for (int i = 0; i < 9; ++i) {
        std::cout << info.R[i];
        if (i + 1 < 9) std::cout << ", ";
    }
    std::cout << "]\n";

    std::cout << "  P (raw) = [";
    for (int i = 0; i < 12; ++i) {
        std::cout << info.P[i];
        if (i + 1 < 12) std::cout << ", ";
    }
    std::cout << "]\n";
    std::cout << ANSI_RESET;
}

// Build a rectified CameraInfo given optimal intrinsics and projection
static sensor_msgs::CameraInfo makeRectifiedCameraInfo(
    const sensor_msgs::CameraInfo& original,
    const cv::Mat& K_optimal,
    const cv::Mat& P_optimal,
    const cv::Size& image_size)
{
    sensor_msgs::CameraInfo out = original;

    // rectified image size
    out.width  = image_size.width;
    out.height = image_size.height;

    // zero distortion after rectification (5: k1, k2, t1, t2, k3)
    out.D.assign(5, 0.0);
    out.distortion_model = "plumb_bob";

    // R = identity (R is boost::array<double, 9>, so assign takes only a value)
    out.R.assign(0.0);                 // zero all entries
    out.R[0] = out.R[4] = out.R[8] = 1.0;

    // K from K_optimal
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out.K[r * 3 + c] = K_optimal.at<double>(r, c);
        }
    }

    // P from P_optimal
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
            out.P[r * 4 + c] = P_optimal.at<double>(r, c);
        }
    }

    return out;
}


// Topic comparison helper (handle leading / inconsistencies)
static bool topicMatches(const std::string& t, const std::string& target) {
    if (target.empty()) return false;
    if (t == target) return true;
    if (target[0] == '/' && t == target.substr(1)) return true;
    if (!t.empty() && t[0] == '/' && t.substr(1) == target) return true;
    return false;
}

// Helper to print cv::Mat basic info
static void printMatInfo(const cv::Mat& m, const std::string& label) {
    std::cout << label << ": rows=" << m.rows
              << ", cols=" << m.cols
              << ", channels=" << m.channels()
              << ", depth=" << m.depth()
              << ", type=" << m.type()
              << ", step=" << m.step
              << ", isContinuous=" << (m.isContinuous() ? "true" : "false")
              << "\n";
}

// Compute min/max (ignoring NaN/inf) for CV_32F single-channel
static bool computeDepthMinMax(const cv::Mat& depth_f,
                               double& minVal,
                               double& maxVal,
                               size_t& nanCount,
                               size_t& infCount) {
    if (depth_f.empty() || depth_f.type() != CV_32FC1) {
        std::cerr << "[Depth] computeDepthMinMax: invalid mat (empty or not CV_32FC1)\n";
        return false;
    }

    minVal = std::numeric_limits<double>::infinity();
    maxVal = -std::numeric_limits<double>::infinity();
    nanCount = 0;
    infCount = 0;

    const int rows = depth_f.rows;
    const int cols = depth_f.cols;

    for (int r = 0; r < rows; ++r) {
        const float* rowPtr = depth_f.ptr<float>(r);
        for (int c = 0; c < cols; ++c) {
            float v = rowPtr[c];
            if (std::isnan(v)) {
                ++nanCount;
                continue;
            }
            if (!std::isfinite(v)) {
                ++infCount;
                continue;
            }
            if (v < minVal) minVal = v;
            if (v > maxVal) maxVal = v;
        }
    }

    if (!std::isfinite(minVal) || !std::isfinite(maxVal)) {
        std::cerr << "[Depth] computeDepthMinMax: no finite values found\n";
        return false;
    }

    if (minVal == maxVal) {
        std::cerr << "[Depth] computeDepthMinMax: min==max (" << minVal << "); cannot normalize\n";
        return false;
    }

    return true;
}

// Map CV_32F depth to CV_8U using given min/max, ignoring NaN/inf
static void depthToU8WithMinMax(const cv::Mat& depth_f,
                                cv::Mat& depth_u8,
                                double minVal,
                                double maxVal) {
    depth_u8.create(depth_f.size(), CV_8U);

    const int rows = depth_f.rows;
    const int cols = depth_f.cols;
    const double invRange = 255.0 / (maxVal - minVal);

    for (int r = 0; r < rows; ++r) {
        const float* rowPtr = depth_f.ptr<float>(r);
        uchar* outRow = depth_u8.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c) {
            float v = rowPtr[c];
            if (!std::isfinite(v)) {
                outRow[c] = 0;
                continue;
            }
            double x = (static_cast<double>(v) - minVal) * invRange;
            if (x < 0.0) x = 0.0;
            if (x > 255.0) x = 255.0;
            outRow[c] = static_cast<uchar>(x + 0.5);
        }
    }
}

// Decode depth, resize to target_size, and produce a single colorized depth image.
// No geometric rectification or remap is applied to depth.
static bool decodeAndColorizeDepth(const rosbag::MessageInstance& depth_msg,
                                   const cv::Size& target_size,
                                   cv::Mat& depth_color)
{
    cv::Mat depth_raw;

    std::cout << "[Depth] decodeAndColorizeDepth: target_size="
              << target_size.width << "x" << target_size.height << "\n";

    // Try raw Image first
    if (auto d_raw = depth_msg.instantiate<sensor_msgs::Image>()) {
        std::cout << "[Depth] Message is sensor_msgs::Image\n";
        cv_bridge::CvImageConstPtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvShare(d_raw);
        } catch (const cv_bridge::Exception& e) {
            std::cerr << "cv_bridge exception (depth Image): " << e.what() << "\n";
            return false;
        }
        // Deep copy to own the data (avoid dangling pointer when cv_ptr/d_raw go out of scope)
        depth_raw = cv_ptr->image.clone();
    } else if (auto d_cmp = depth_msg.instantiate<sensor_msgs::CompressedImage>()) {
        std::cout << "[Depth] Message is sensor_msgs::CompressedImage\n";
        const std::vector<uint8_t>& data = d_cmp->data;
        if (data.empty()) {
            std::cerr << "Compressed depth has empty data; skipping\n";
            return false;
        }
        cv::Mat buf(1, static_cast<int>(data.size()), CV_8UC1,
                    const_cast<uint8_t*>(data.data()));
        depth_raw = cv::imdecode(buf, cv::IMREAD_UNCHANGED);
        if (depth_raw.empty()) {
            std::cerr << "imdecode failed for depth; skipping\n";
            return false;
        }
    } else {
        std::cerr << "Depth message is not Image or CompressedImage; skipping\n";
        return false;
    }

    if (depth_raw.empty()) {
        std::cerr << "[Depth] Decoded depth is empty; skipping\n";
        return false;
    }

    printMatInfo(depth_raw, "[Depth] depth_raw");

    // Infer type and convert to float
    cv::Mat depth_f;

    int depthDepth = depth_raw.depth();
    int depthChannels = depth_raw.channels();

    std::cout << "[Depth] depth_raw depth=" << depthDepth
              << ", channels=" << depthChannels << "\n";

    if (depthDepth == CV_32F && depthChannels == 1) {
        std::cout << "[Depth] Interpreting as CV_32F depth; using as-is (no convertTo)\n";
        depth_f = depth_raw;  // already deep-owned by clone above
    } else if (depthDepth == CV_16U && depthChannels == 1) {
        std::cout << "[Depth] Interpreting as CV_16U depth; converting to CV_32F\n";
        depth_raw.convertTo(depth_f, CV_32F);
    } else if (depthDepth == CV_8U && depthChannels == 1) {
        std::cout << "[Depth] Interpreting as CV_8U depth; converting to CV_32F\n";
        depth_raw.convertTo(depth_f, CV_32F);
    } else {
        std::cout << "[Depth] Unexpected depth type (depth=" << depthDepth
                  << ", channels=" << depthChannels
                  << "); converting to CV_32F anyway\n";
        depth_raw.convertTo(depth_f, CV_32F);
    }

    if (depth_f.empty()) {
        std::cerr << "[Depth] depth_f is empty right after conversion; skipping\n";
        return false;
    }
    printMatInfo(depth_f, "[Depth] depth_f after convert / alias");

    // Ensure CV_32FC1
    if (depth_f.type() != CV_32FC1) {
        std::cout << "[Depth] depth_f is not CV_32FC1 after conversion; enforcing CV_32FC1\n";
        depth_f.convertTo(depth_f, CV_32F);
    }
    printMatInfo(depth_f, "[Depth] depth_f after type enforcement");

    // Pure resize (no rectification / remap); only to match RGB resolution
    if (depth_f.size() != target_size &&
        target_size.width > 0 && target_size.height > 0) {
        std::cout << "[Depth] Resizing depth_f from "
                  << depth_f.cols << "x" << depth_f.rows
                  << " to " << target_size.width << "x" << target_size.height
                  << " (INTER_NEAREST)\n";
        cv::resize(depth_f, depth_f, target_size, 0, 0, cv::INTER_NEAREST);
    }

    if (depth_f.empty()) {
        std::cerr << "[Depth] Depth after resize is empty; skipping\n";
        return false;
    }
    printMatInfo(depth_f, "[Depth] depth_f after resize");

    // Compute min/max once
    double minVal = 0.0;
    double maxVal = 0.0;
    size_t nanCount = 0;
    size_t infCount = 0;

    if (!computeDepthMinMax(depth_f, minVal, maxVal, nanCount, infCount)) {
        std::cerr << "[Depth] Failed to compute min/max; nanCount=" << nanCount
                  << ", infCount=" << infCount << "\n";
        return false;
    }

    std::cout << "[Depth] minVal=" << minVal
              << ", maxVal=" << maxVal
              << ", nanCount=" << nanCount
              << ", infCount=" << infCount << "\n";

    // Colorized depth (single output, in whatever geometry the depth is already in)
    cv::Mat depth_u8;
    std::cout << "[Depth] Mapping depth_f -> depth_u8 using custom min/max\n";
    depthToU8WithMinMax(depth_f, depth_u8, minVal, maxVal);
    printMatInfo(depth_u8, "[Depth] depth_u8");

    cv::applyColorMap(depth_u8, depth_color, cv::COLORMAP_JET);
    printMatInfo(depth_color, "[Depth] depth_color");

    return !depth_color.empty();
}

// Simple line detection + overlay using Canny + HoughLinesP
static void overlayDetectedLines(cv::Mat& bgr) {
    if (!ENABLE_LINE_DETECTION) return;
    if (bgr.empty() || bgr.channels() < 3) return;

    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

    cv::GaussianBlur(gray, gray, cv::Size(5, 5), 1.5, 1.5);

    cv::Mat edges;
    cv::Canny(gray, edges, 50.0, 150.0, 3);

    std::vector<cv::Vec4i> lines;
    cv::HoughLinesP(edges, lines,
                    1.0,                 // rho
                    CV_PI / 180.0,       // theta
                    80,                  // threshold
                    50.0,                // min line length
                    10.0);               // max line gap

    for (const auto& l : lines) {
        cv::line(bgr,
                 cv::Point(l[0], l[1]),
                 cv::Point(l[2], l[3]),
                 cv::Scalar(0, 255, 0), // green lines
                 2,
                 cv::LINE_AA);
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "rectify_from_bag");

    // Allowed:
    //  RGB-only (no CameraInfo):                 3 args
    //  RGB-only (with CameraInfo):              4 args
    //  RGB + depth (no CameraInfo):             5 args
    //  RGB + depth (with CameraInfos):          7 args
    if (argc != 3 && argc != 4 && argc != 5 && argc != 7) {
        std::cerr << "Usage:\n"
                  << "  RGB-only (no CameraInfo):\n    " << argv[0]
                  << " RGB_BAG_PATH RGB_IMAGE_TOPIC\n"
                  << "  RGB-only (with CameraInfo):\n    " << argv[0]
                  << " RGB_BAG_PATH RGB_IMAGE_TOPIC RGB_CAMERA_INFO_TOPIC\n"
                  << "  RGB + depth (no CameraInfo):\n    " << argv[0]
                  << " RGB_BAG_PATH RGB_IMAGE_TOPIC DEPTH_BAG_PATH DEPTH_IMAGE_TOPIC\n"
                  << "  RGB + depth (with CameraInfos):\n    " << argv[0]
                  << " RGB_BAG_PATH RGB_IMAGE_TOPIC RGB_CAMERA_INFO_TOPIC"
                  << " DEPTH_BAG_PATH DEPTH_IMAGE_TOPIC DEPTH_CAMERA_INFO_TOPIC\n";
        return 1;
    }

    const bool use_depth = (argc == 5 || argc == 7);

    std::string rgb_bag_path;
    std::string rgb_image_topic;
    std::string rgb_info_topic;   // may be empty (no CameraInfo)

    std::string depth_bag_path;
    std::string depth_image_topic;
    std::string depth_info_topic; // unused, but kept for completeness

    if (!use_depth) {
        // RGB-only
        rgb_bag_path    = argv[1];
        rgb_image_topic = argv[2];
        if (argc == 4) {
            rgb_info_topic = argv[3];
        } else {
            rgb_info_topic.clear(); // no CameraInfo
        }
    } else {
        // RGB + depth
        if (argc == 5) {
            // No CameraInfo topics at all
            rgb_bag_path      = argv[1];
            rgb_image_topic   = argv[2];
            rgb_info_topic.clear();

            depth_bag_path    = argv[3];
            depth_image_topic = argv[4];
            depth_info_topic.clear();
        } else { // argc == 7
            rgb_bag_path      = argv[1];
            rgb_image_topic   = argv[2];
            rgb_info_topic    = argv[3];

            depth_bag_path    = argv[4];
            depth_image_topic = argv[5];
            depth_info_topic  = argv[6];
        }
    }

    const bool have_camera_info_topic = !rgb_info_topic.empty();
    const bool rgb_topic_is_rectified =
        (rgb_image_topic.find("rect") != std::string::npos);

    if (rgb_topic_is_rectified) {
        std::cout << ANSI_ORANGE
                  << "RGB image topic '" << rgb_image_topic
                  << "' contains 'rect'; assuming images are already rectified. "
                  << "No additional cv::remap() rectification will be applied.\n"
                  << ANSI_RESET;
    }

    // Calibration (K, D, R, P) and rectification maps.
    // K,D are the raw intrinsics used for distortion correction; K_optimal is
    // the rectified / visualization intrinsics used for projection (including depth).
    cv::Mat K, D, R, P;
    cv::Mat K_optimal;          // rectified / optimal intrinsics
    cv::Mat map1, map2;
    bool maps_initialized = false;
    cv::Size map_size;
    bool have_calibration = false;

    // Store original and rectified CameraInfo
    sensor_msgs::CameraInfo original_rgb_cam_info;
    bool have_original_rgb_cam_info = false;
    sensor_msgs::CameraInfo rectified_rgb_cam_info;
    bool have_rectified_rgb_cam_info = false;

    // Prefer custom rational_polynomial model for distortion if available
    RationalPolynomialModel custom_model{};
    bool have_custom_model = getCustomRationalModelForTopic(rgb_image_topic, custom_model);
    if (have_custom_model) {
        rationalModelToCalibration(custom_model, K, D, R, P);
        have_calibration = true;
        std::cout << ANSI_ORANGE
                  << "Using custom rational_polynomial calibration for topic '"
                  << rgb_image_topic << "' for distortion correction\n"
                  << ANSI_RESET;
        printIntrinsics(K, "Initial (custom) intrinsics (raw K)");
        printDistortion(D, "Initial (custom) distortion (raw D)");
        printProjection(P, "Initial (custom) projection (raw P)");
    } else if (!have_camera_info_topic) {
        std::cerr << "No CameraInfo topic provided and no custom model match "
                  << "for image topic '" << rgb_image_topic << "'.\n";
    }

    // Open RGB bag
    rosbag::Bag rgb_bag;
    try {
        rgb_bag.open(rgb_bag_path, rosbag::bagmode::Read);
    } catch (const rosbag::BagException& e) {
        std::cerr << "Failed to open RGB bag: " << e.what() << "\n";
        return 1;
    }

    rosbag::Bag depth_bag;
    rosbag::View depth_view;
    rosbag::View::const_iterator depth_it;
    rosbag::View::const_iterator depth_end;

    if (use_depth) {
        try {
            depth_bag.open(depth_bag_path, rosbag::bagmode::Read);
        } catch (const rosbag::BagException& e) {
            std::cerr << "Failed to open depth bag: " << e.what() << "\n";
            return 1;
        }

        // Depth view over depth image only (ignore depth CameraInfo)
        std::vector<std::string> depth_topics;
        depth_topics.push_back(depth_image_topic);

        depth_view.addQuery(depth_bag, rosbag::TopicQuery(depth_topics));
        depth_it      = depth_view.begin();
        depth_end     = depth_view.end();
    }

    // RGB view over image (+ CameraInfo if provided)
    std::vector<std::string> rgb_topics;
    rgb_topics.push_back(rgb_image_topic);
    if (have_camera_info_topic) {
        rgb_topics.push_back(rgb_info_topic);
    }
    rosbag::View rgb_view(rgb_bag, rosbag::TopicQuery(rgb_topics));

    bool had_messages  = false;
    size_t num_infos   = 0;
    size_t num_images  = 0;

    cv::namedWindow("distorted vs rectified with depth", cv::WINDOW_NORMAL);
    bool paused = false;

    // track whether we already resized the window to the canvas size
    bool window_initialized = false;

    for (const rosbag::MessageInstance& m : rgb_view) {
        had_messages = true;
        const std::string& topic = m.getTopic();

        // RGB CameraInfo (only used if a topic is configured)
        if (have_camera_info_topic && topicMatches(topic, rgb_info_topic)) {
            auto info = m.instantiate<sensor_msgs::CameraInfo>();
            if (!info) {
                std::cerr << "Failed to deserialize CameraInfo on topic "
                          << topic << "\n";
                continue;
            }

            ++num_infos;

            printCameraInfoMsg(*info, "RGB CameraInfo message (raw values)");
            original_rgb_cam_info    = *info;
            have_original_rgb_cam_info = true;

            // Only use CameraInfo for calibration if no custom model was found
            if (!have_custom_model) {
                cameraInfoToCalibration(*info, K, D, R, P);
                have_calibration   = true;
                maps_initialized   = false;

                printIntrinsics(K, "Intrinsics from CameraInfo (raw K)");
                printDistortion(D, "Distortion from CameraInfo (raw D)");
                printProjection(P, "Projection from CameraInfo (raw P)");
            }
            continue;
        }

        // RGB Image (raw or compressed)
        if (topicMatches(topic, rgb_image_topic)) {
            cv::Mat distorted;
            ros::Time rgb_stamp;

            // Try raw Image first
            if (auto img_raw = m.instantiate<sensor_msgs::Image>()) {
                rgb_stamp = img_raw->header.stamp;

                cv_bridge::CvImageConstPtr cv_ptr;
                try {
                    cv_ptr = cv_bridge::toCvShare(img_raw);
                } catch (const cv_bridge::Exception& e) {
                    std::cerr << "cv_bridge exception (RGB Image) on "
                              << topic << ": " << e.what() << "\n";
                    continue;
                }
                // Deep copy to own the data
                distorted = cv_ptr->image.clone();
            } else if (auto img_cmp = m.instantiate<sensor_msgs::CompressedImage>()) {
                rgb_stamp = img_cmp->header.stamp;

                const std::vector<uint8_t>& data = img_cmp->data;
                if (data.empty()) {
                    std::cerr << "Compressed RGB has empty data on topic "
                              << topic << "; skipping\n";
                    continue;
                }
                cv::Mat buf(1, static_cast<int>(data.size()), CV_8UC1,
                            const_cast<uint8_t*>(data.data()));
                distorted = cv::imdecode(buf, cv::IMREAD_COLOR);
                if (distorted.empty()) {
                    std::cerr << "imdecode failed for RGB on topic "
                              << topic << "; skipping\n";
                    continue;
                }
            } else {
                std::cerr << "Message on topic " << topic
                          << " is not sensor_msgs/Image or sensor_msgs/CompressedImage; skipping\n";
                continue;
            }

            if (!have_calibration) {
                std::cerr << "RGB image received but no calibration available "
                          << "(no valid CameraInfo and no matching custom model); "
                          << "skipping this image\n";
                continue;
            }

            if (distorted.empty()) {
                std::cerr << "Decoded RGB image is empty on topic "
                          << topic << "; skipping\n";
                continue;
            }

            ++num_images;

            if (!maps_initialized || map_size != distorted.size()) {
                // Default rectified size: same as input image
                map_size = distorted.size();

                // Save original calibration before we derive optimal/rectified parameters
                cv::Mat K_raw = K.clone();  // from custom rational OR CameraInfo
                cv::Mat D_raw = D.clone();
                cv::Mat P_raw = P.clone();

                if (rgb_topic_is_rectified) {
                    std::cout << ANSI_ORANGE
                              << "RGB image topic '" << rgb_image_topic
                              << "' is treated as already rectified; "
                              << "skipping computation of undistort/rectify maps.\n"
                              << ANSI_RESET;

                    K_optimal = K_raw.clone();
                    if (!P_raw.empty()) {
                        P = P_raw.clone();
                    } else if (!K_optimal.empty()) {
                        P = cv::Mat::zeros(3, 4, CV_64F);
                        K_optimal.copyTo(P(cv::Rect(0, 0, 3, 3)));
                    }

                    printIntrinsics(K_raw, "RGB intrinsics (already rectified, K_raw)");
                    printDistortion(D_raw, "RGB distortion (already rectified, D_raw)");
                    printProjection(P, "RGB projection (already rectified, P)");

                    // Rectified CameraInfo for already-rectified topic
                    if (have_original_rgb_cam_info) {
                        rectified_rgb_cam_info =
                            makeRectifiedCameraInfo(original_rgb_cam_info,
                                                    K_optimal,
                                                    P,
                                                    map_size);
                        have_rectified_rgb_cam_info = true;
                        printCameraInfoMsg(rectified_rgb_cam_info,
                                           "Rectified RGB CameraInfo (already-rectified topic)");
                    }

                    map1.release();
                    map2.release();
                    maps_initialized = false;
                } else {
                    if (FORCE_RECTIFIED_INTRINSICS_TO_ZED2I_FHD) {
                        std::cout << ANSI_ORANGE
                                  << "Rectification: using custom rational_polynomial K,D for distortion\n"
                                  << "and FORCING ZED2i FHD rectified intrinsics "
                                  << "(fx=fy=1052.814087, cx=956.342041, cy=553.955444).\n"
                                  << ANSI_RESET;

                        if (map_size.width != 1920 || map_size.height != 1080) {
                            std::cerr << "[WARN] Forcing ZED2i FHD intrinsics on "
                                      << map_size.width << "x" << map_size.height
                                      << " image. Expected 1920x1080.\n";
                        }

                        // Build forced K for rectified camera (visualization / cropping)
                        cv::Mat K_forced = cv::Mat::zeros(3, 3, CV_64F);
                        K_forced.at<double>(0, 0) = 1052.814087;
                        K_forced.at<double>(1, 1) = 1052.814087;
                        K_forced.at<double>(0, 2) = 956.342041;
                        K_forced.at<double>(1, 2) = 553.955444;
                        K_forced.at<double>(2, 2) = 1.0;

                        // Distortion correction uses K_raw, D_raw; newCameraMatrix = K_forced
                        cv::initUndistortRectifyMap(
                            K_raw, D_raw, R, K_forced,
                            map_size, CV_32FC1, map1, map2
                        );

                        // Visualization intrinsics
                        K_optimal = K_forced.clone();
                    } else if (KEEP_ORIGINAL_INTRINSICS_FOR_RECTIFICATION) {
                        std::cout << ANSI_ORANGE
                                  << "Rectification: keeping ORIGINAL intrinsics (K_optimal = K_raw); "
                                  << "borders may be black.\n"
                                  << ANSI_RESET;

                        K_optimal = K_raw.clone();
                        cv::initUndistortRectifyMap(
                            K_raw, D_raw, R, K_optimal, map_size, CV_32FC1, map1, map2
                        );
                    } else {
                        // Let OpenCV choose an optimal new camera matrix
                        cv::Rect valid_roi;
                        double alpha = 0.0;  // 0 => crop borders, 1 => keep all pixels
                        K_optimal = cv::getOptimalNewCameraMatrix(
                            K_raw, D_raw, map_size,
                            alpha,
                            map_size,
                            &valid_roi,
                            true  // center principal point
                        );

                        // Build undistort-rectify maps with optimal new camera matrix
                        cv::initUndistortRectifyMap(
                            K_raw, D_raw, R, K_optimal, map_size, CV_32FC1, map1, map2
                        );
                    }

                    // For any subsequent projection, use K_optimal.
                    P = cv::Mat::zeros(3, 4, CV_64F);
                    K_optimal.copyTo(P(cv::Rect(0, 0, 3, 3)));

                    // Print original (raw) calibration and rectified/optimal in orange
                    printIntrinsics(K_raw, "RGB intrinsics BEFORE rectification (K_raw)");
                    printDistortion(D_raw, "RGB distortion BEFORE rectification (D_raw)");
                    printProjection(P_raw, "RGB projection BEFORE rectification (P_raw)");

                    printIntrinsics(K_optimal, "RGB intrinsics AFTER rectification (K_optimal)");
                    if (!D_raw.empty()) {
                        cv::Mat D_rectified = cv::Mat::zeros(D_raw.rows, D_raw.cols, D_raw.type());
                        printDistortion(D_rectified, "RGB distortion AFTER rectification (D_rectified = 0)");
                    } else {
                        std::cout << ANSI_ORANGE
                                  << "RGB distortion AFTER rectification (D_rectified): none (no original D)\n"
                                  << ANSI_RESET;
                    }
                    printProjection(P, "RGB projection AFTER rectification (P_optimal)");

                    maps_initialized = true;

                    // Build rectified CameraInfo (K_optimal, P, zero D, identity R)
                    if (have_original_rgb_cam_info) {
                        rectified_rgb_cam_info =
                            makeRectifiedCameraInfo(original_rgb_cam_info,
                                                    K_optimal,
                                                    P,
                                                    map_size);
                        have_rectified_rgb_cam_info = true;
                        printCameraInfoMsg(rectified_rgb_cam_info,
                                           "Rectified RGB CameraInfo (after rectification)");
                    }
                }
            }

            // Rectify RGB (or pass-through if topic is already rectified)
            cv::Mat rectified;
            if (rgb_topic_is_rectified) {
                rectified = distorted.clone();
            } else {
                cv::remap(distorted,
                          rectified,
                          map1,
                          map2,
                          cv::INTER_LINEAR,
                          cv::BORDER_CONSTANT,
                          cv::Scalar(0, 0, 0));
            }

            if (rectified.empty()) {
                std::cerr << "Rectified RGB image is empty; skipping\n";
                continue;
            }

            // Depth overlay is optional (single, non-rectified depth colormap)
            cv::Mat depth_color;
            bool have_depth_for_frame = false;

            if (use_depth && depth_view.size() > 0) {
                // Strict one-time, exact timestamp matching:
                // advance depth_it, discarding old depth messages,
                // and use a depth frame only if its header.stamp == rgb_stamp.
                while (depth_it != depth_end) {
                    ros::Time depth_stamp;
                    bool stamp_ok = false;

                    if (auto d_img = depth_it->instantiate<sensor_msgs::Image>()) {
                        depth_stamp = d_img->header.stamp;
                        stamp_ok = true;
                    } else if (auto d_cmp = depth_it->instantiate<sensor_msgs::CompressedImage>()) {
                        depth_stamp = d_cmp->header.stamp;
                        stamp_ok = true;
                    }

                    if (!stamp_ok) {
                        ++depth_it;
                        continue;
                    }

                    if (depth_stamp < rgb_stamp) {
                        // depth is older than this RGB; discard permanently
                        ++depth_it;
                        continue;
                    } else if (depth_stamp == rgb_stamp) {
                        // exact match; consume and use once
                        std::cout << "[Depth] Decoding depth for current RGB frame (exact timestamp match)\n";
                        if (decodeAndColorizeDepth(*depth_it,
                                                   rectified.size(),  // visualize depth in rectified RGB geometry
                                                   depth_color)) {
                            have_depth_for_frame = true;
                        } else {
                            std::cerr << "[Depth] decodeAndColorizeDepth returned false\n";
                        }
                        ++depth_it;  // consume so this depth image cannot be reused
                        break;
                    } else { // depth_stamp > rgb_stamp
                        // no depth for this RGB (since view is time-ordered); keep depth_it for future RGBs
                        break;
                    }
                }

                if (!have_depth_for_frame) {
                    std::cerr << "[Depth] No depth message with EXACT matching timestamp for this RGB frame\n";
                }
            }

            // Overlay depth: only on rectified RGB image
            cv::Mat distorted_display = distorted.clone();
            cv::Mat rectified_display = rectified.clone();

            if (have_depth_for_frame && !depth_color.empty()) {
                const double alpha_depth = 0.6;
                const double alpha_rgb   = 0.4;

                cv::addWeighted(depth_color, alpha_depth,
                                rectified,   alpha_rgb,
                                0.0,         rectified_display);
            }

            // Line detection overlay (optional)
            if (ENABLE_LINE_DETECTION) {
                overlayDetectedLines(distorted_display);
                overlayDetectedLines(rectified_display);
            }

            // Compose side-by-side canvas
            cv::Mat canvas(distorted_display.rows,
                           distorted_display.cols * 2,
                           distorted_display.type());

            distorted_display.copyTo(
                canvas(cv::Rect(0, 0,
                                distorted_display.cols,
                                distorted_display.rows)));
            rectified_display.copyTo(
                canvas(cv::Rect(distorted_display.cols, 0,
                                rectified_display.cols,
                                rectified_display.rows)));

            std::string left_label;
            std::string right_label;

            if (use_depth && have_depth_for_frame) {
                left_label  = "Distorted";
                right_label = "Rectified + depth";
            } else {
                left_label  = "Distorted";
                right_label = "Rectified";
            }

            cv::putText(canvas,
                        left_label,
                        cv::Point(30, 40),
                        cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        CV_RGB(255, 255, 255), 2, cv::LINE_AA);
            cv::putText(canvas,
                        right_label,
                        cv::Point(distorted_display.cols + 30, 40),
                        cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        CV_RGB(255, 255, 255), 2, cv::LINE_AA);

            // On the first frame, set the window size to the full canvas size
            if (!window_initialized) {
                cv::resizeWindow("distorted vs rectified with depth",
                                 canvas.cols, canvas.rows);
                window_initialized = true;
            }

            cv::imshow("distorted vs rectified with depth", canvas);

            // Pause / resume / quit
            bool quit = false;
            while (true) {
                int key = cv::waitKey(30);

                if (key == 'p') {
                    paused = !paused;
                    std::cout << (paused ? "Paused\n" : "Resumed\n");
                } else if (key == 27 || key == 'q') { // ESC or 'q'
                    quit = true;
                    break;
                }

                if (!paused) {
                    break;  // continue playback
                }
            }

            if (quit) {
                break;  // break out of RGB loop
            }
        }
    }

    if (!had_messages) {
        std::cerr << "No RGB messages found in bag '" << rgb_bag_path
                  << "' for topics:\n  image: " << rgb_image_topic;
        if (have_camera_info_topic) {
            std::cerr << "\n  camera_info: " << rgb_info_topic;
        }
        std::cerr << "\n";
    } else {
        if (have_camera_info_topic && num_infos == 0) {
            std::cerr << "No valid sensor_msgs/CameraInfo messages received on topic "
                      << rgb_info_topic << "\n";
        }
        if (num_images == 0) {
            std::cerr << "No valid RGB sensor_msgs/Image or sensor_msgs/CompressedImage "
                      << "messages received on topic " << rgb_image_topic << "\n";
        }
    }

    rgb_bag.close();
    if (use_depth) {
        depth_bag.close();
    }
    return 0;
}
