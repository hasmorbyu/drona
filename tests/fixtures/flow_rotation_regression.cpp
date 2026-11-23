// Image-only diagnostic against the actual linked OpticalFlow library.
// Synthetic transformations and known image geometry are NOT flight evidence.
// Usage: binary degrees_per_frame dx_per_frame dy_per_frame seed center_px
//               [source_texture_png|-] [image_output_prefix|-]
//               [configured|blank|insufficient|degenerate|tilt|gap]
#include <opencv2/opencv.hpp>
#include "flow_opencv.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>

int main(int argc, char **argv) {
    if (argc < 6) return 2;
    const double degrees = std::stod(argv[1]);
    const double dx = std::stod(argv[2]), dy = std::stod(argv[3]);
    const int seed = std::stoi(argv[4]);
    const double principal = std::stod(argv[5]);
    const std::string mode = argc > 8 ? argv[8] : "default";
    const int canvas = 300, origin = 100, image_size = 100;
    const double focal = 50. / std::tan(.733038 / 2.);
    const cv::Point2f center(origin + principal, origin + principal);
    cv::Mat source;
    if (argc > 6 && std::string(argv[6]) != "-") {
        cv::Mat loaded = cv::imread(argv[6], cv::IMREAD_GRAYSCALE);
        if (loaded.empty()) return 3;
        const int side = std::min(loaded.rows, loaded.cols);
        cv::Mat square = loaded(cv::Rect((loaded.cols-side)/2,
                                         (loaded.rows-side)/2, side, side));
        cv::resize(square, source, cv::Size(canvas, canvas));
    } else {
        source.create(canvas, canvas, CV_8UC1);
        cv::RNG random(seed);
        random.fill(source, cv::RNG::UNIFORM, 0, 255);
        cv::GaussianBlur(source, source, cv::Size(3, 3), .6);
        // Asymmetric feature availability is a legitimate image condition.
        // Keep ample measured texture, while avoiding a perfectly balanced grid.
        cv::Mat blurred;
        cv::GaussianBlur(source, blurred, cv::Size(17, 17), 3.);
        blurred(cv::Rect(155, 0, 145, 300)).copyTo(source(cv::Rect(155, 0, 145, 300)));
    }
    if (mode == "blank") source.setTo(128);
    if (mode == "degenerate") {
        source.setTo(128);
        cv::RNG random(seed);
        cv::Mat strip = source(cv::Rect(142, 0, 6, canvas));
        random.fill(strip, cv::RNG::UNIFORM, 0, 255);
    }
    // Fresh process per case: upstream tracker and limiter have static state.
    OpticalFlowOpenCV flow(focal, focal, mode == "gap" ? 10 : 50, image_size, image_size,
                          mode == "insufficient" ? 6 : 20);
    if (mode == "configured") flow.setCameraMatrix(focal, focal, principal, principal);
    const double total_angle = mode == "tilt" ? 5. : 90.;
    const int steps = degrees == 0. ? 90 : std::ceil(total_angle / std::abs(degrees));
    cv::Mat previous = cv::Mat::eye(3, 3, CV_64F);
    double accumulated_x = 0., accumulated_y = 0.;
    int sentinel_frames = 0;
    std::cout << std::setprecision(12);
    for (int frame_index = 0; frame_index <= 20 + steps + 10; ++frame_index) {
        const int motion_frame = std::min(steps, std::max(0, frame_index-20));
        const double angle = motion_frame * degrees;
        cv::Mat affine = cv::getRotationMatrix2D(center, angle, 1.);
        affine.at<double>(0, 2) += motion_frame * dx;
        affine.at<double>(1, 2) += motion_frame * dy;
        cv::Mat current = cv::Mat::eye(3, 3, CV_64F);
        affine.copyTo(current(cv::Rect(0, 0, 3, 2)));
        if (mode == "tilt") {
            const double theta = angle * CV_PI / 180.;
            const cv::Mat rotation = (cv::Mat_<double>(3, 3) <<
                std::cos(theta), 0, std::sin(theta),
                0, 1, 0, -std::sin(theta), 0, std::cos(theta));
            const cv::Mat camera = (cv::Mat_<double>(3, 3) <<
                focal, 0, center.x, 0, focal, center.y, 0, 0, 1);
            current = camera * rotation * camera.inv();
        }
        cv::Mat relative = current * previous.inv();
        cv::Mat point = (cv::Mat_<double>(3, 1) << center.x, center.y, 1.);
        cv::Mat moved = relative * point;
        accumulated_x += moved.at<double>(0)/moved.at<double>(2)-center.x;
        accumulated_y += moved.at<double>(1)/moved.at<double>(2)-center.y;
        previous = current;
        cv::Mat warped;
        cv::warpPerspective(source, warped, current, source.size(), cv::INTER_LINEAR);
        // Clone is essential: library accepts a tightly packed 100x100 array.
        cv::Mat image = warped(cv::Rect(origin, origin, image_size, image_size)).clone();
        // One absent image measurement inside a longer integration window.
        // Textured observations resume before that window is published.
        if (mode == "gap" && frame_index == 20) image.setTo(128);
        if (argc > 7 && std::string(argv[7]) != "-"
            && (frame_index == 20 || frame_index == 20 + steps)) {
            cv::imwrite(std::string(argv[7]) + (frame_index == 20 ? "-start.png" : "-end.png"), image);
        }
        int dt = 20000;
        float fx = 0., fy = 0.;
        const int quality = flow.calcFlow(image.data, (frame_index+1)*20000, dt, fx, fy);
        if (quality >= 0) {
            std::vector<cv::KeyPoint> raw_corners;
            cv::FAST(image, raw_corners, 10);
            const double expected_x = std::atan2(accumulated_x, focal);
            const double expected_y = std::atan2(accumulated_y, focal);
            const char *phase = frame_index <= 20 ? "warmup" :
                (frame_index <= 20 + steps ? "motion" : "settle");
            std::cout << "{\"frame\":" << frame_index
                      << ",\"phase\":\"" << phase << "\",\"angle_deg\":" << angle
                      << ",\"focal_px\":" << focal
                      << ",\"quality\":" << quality << ",\"dt_us\":" << dt
                      << ",\"raw_full_frame_fast_corners\":" << raw_corners.size()
                      << ",\"flow_rad\":[" << fx << ',' << fy << ']'
                      << ",\"expected_center_flow_rad\":[" << expected_x << ',' << expected_y << "]}\n";
            accumulated_x = accumulated_y = 0.;
        } else if (quality == -1) ++sentinel_frames;
        else return 4;
    }
    std::cout << "{\"kind\":\"limiter\",\"sentinel_frames\":" << sentinel_frames << "}\n";
}
