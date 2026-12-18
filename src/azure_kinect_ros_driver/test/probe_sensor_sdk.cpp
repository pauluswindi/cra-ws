// Direct Sensor SDK diagnostic: no ROS, Body Tracking, image conversion or rendering.
// Writes timestamps and metrics only; never stores image payloads.
#include <k4a/k4a.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

using Clock = std::chrono::steady_clock;
static volatile std::sig_atomic_t interrupted = 0;
static void interrupt(int) { interrupted = 1; }

int main(int argc, char** argv) {
    if (argc != 3 && argc != 4) {
        std::cerr << "Usage: probe_sensor_sdk <seconds> <output-prefix> [--retain-last|--transformation]\n";
        return 2;
    }
    const double duration = std::stod(argv[1]);
    if (duration < 1 || duration > 120) return 2;
    const std::string prefix = argv[2];
    const bool retain_last = argc == 4 && std::string(argv[3]) == "--retain-last";
    const bool create_transform = argc == 4 && std::string(argv[3]) == "--transformation";
    if (argc == 4 && !retain_last && !create_transform) return 2;
    std::signal(SIGINT, interrupt);
    k4a_device_t device = nullptr;
    k4a_capture_t retained_capture = nullptr;
    k4a_transformation_t transformation = nullptr;
    nlohmann::json report{{"scope", "Direct Sensor SDK, no ROS or body tracker"},
                          {"requested_s", duration}, {"retain_last_capture", retain_last}, {"create_transformation", create_transform}, {"passed_duration", false}};
    std::atomic<bool> imu_running{false};
    std::atomic<unsigned long> imu_samples{0};
    std::thread imu;
    bool cameras_started = false, imu_started = false;
    int code = 0;
    try {
        if (k4a_device_open(K4A_DEVICE_DEFAULT, &device) != K4A_RESULT_SUCCEEDED)
            throw std::runtime_error("Cannot open Kinect; check ownership/device availability");
        auto config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
        config.color_format = K4A_IMAGE_FORMAT_COLOR_MJPG;
        config.color_resolution = K4A_COLOR_RESOLUTION_1536P;
        config.depth_mode = K4A_DEPTH_MODE_WFOV_2X2BINNED;
        config.camera_fps = K4A_FRAMES_PER_SECOND_30;
        config.synchronized_images_only = true;
        config.wired_sync_mode = K4A_WIRED_SYNC_MODE_STANDALONE;
        config.depth_delay_off_color_usec = 0;
        config.subordinate_delay_off_master_usec = 0;
        config.disable_streaming_indicator = false;
        report["profile"] = {{"color", "1536P_MJPG"}, {"depth", "WFOV_2X2BINNED"},
                             {"fps", 30}, {"synchronized_images_only", true},
                             {"timeout_ms", 166}, {"consecutive_timeout_limit", 5}};
        if (create_transform) {
            k4a_calibration_t calibration;
            if (k4a_device_get_calibration(device, config.depth_mode, config.color_resolution,
                                           &calibration) != K4A_RESULT_SUCCEEDED)
                throw std::runtime_error("Cannot get calibration");
            transformation = k4a_transformation_create(&calibration);
            if (!transformation) throw std::runtime_error("Cannot create transformation");
        }
        if (k4a_device_start_cameras(device, &config) != K4A_RESULT_SUCCEEDED)
            throw std::runtime_error("Sensor SDK camera startup failed");
        cameras_started = true;
        if (k4a_device_start_imu(device) != K4A_RESULT_SUCCEEDED)
            throw std::runtime_error("Sensor SDK IMU startup failed");
        imu_started = true;
        imu_running = true;
        imu = std::thread([&] {
            while (imu_running) {
                k4a_imu_sample_t sample;
                if (k4a_device_get_imu_sample(device, &sample, 100) == K4A_WAIT_RESULT_SUCCEEDED)
                    ++imu_samples;
            }
        });
        std::ofstream csv(prefix + ".timestamps.csv");
        csv << "elapsed_s,result,color_timestamp_us,depth_timestamp_us\n";
        const auto began = Clock::now();
        auto last = began;
        unsigned long captures = 0, timeouts = 0, incomplete = 0;
        int consecutive = 0;
        double max_gap = 0.;
        std::string reason = "DURATION_COMPLETE";
        int wait_ms = 4000;
        while (!interrupted && std::chrono::duration<double>(Clock::now() - began).count() < duration) {
            k4a_capture_t capture = nullptr;
            const auto result = k4a_device_get_capture(device, &capture, wait_ms);
            wait_ms = 166;
            // Match the driver's C++ wrapper: old capture survives the next get_capture.
            if (retained_capture) {
                k4a_capture_release(retained_capture);
                retained_capture = nullptr;
            }
            const auto now = Clock::now();
            const double elapsed = std::chrono::duration<double>(now - began).count();
            if (result == K4A_WAIT_RESULT_SUCCEEDED) {
                auto color = k4a_capture_get_color_image(capture);
                auto depth = k4a_capture_get_depth_image(capture);
                csv << elapsed << ",SUCCESS," << (color ? k4a_image_get_device_timestamp_usec(color) : 0)
                    << ',' << (depth ? k4a_image_get_device_timestamp_usec(depth) : 0) << '\n';
                if (!color || !depth) ++incomplete;
                if (color) k4a_image_release(color);
                if (depth) k4a_image_release(depth);
                if (retain_last) {
                    k4a_capture_reference(capture);
                    retained_capture = capture;
                }
                k4a_capture_release(capture);
                if (captures) max_gap = std::max(max_gap, std::chrono::duration<double>(now-last).count());
                last = now;
                ++captures;
                consecutive = 0;
            } else {
                if (capture) k4a_capture_release(capture);
                csv << elapsed << (result == K4A_WAIT_RESULT_TIMEOUT ? ",TIMEOUT,0,0\n" : ",FAILED,0,0\n");
                if (result == K4A_WAIT_RESULT_FAILED) { reason = "SDK_CAPTURE_FAILED"; break; }
                ++timeouts;
                if (++consecutive >= 5) { reason = "FIVE_CONSECUTIVE_TIMEOUTS"; break; }
            }
        }
        if (interrupted) reason = "INTERRUPTED";
        const double elapsed = std::chrono::duration<double>(Clock::now()-began).count();
        report.update({{"reason", reason}, {"capture_observation_s", elapsed}, {"captures", captures},
                       {"timeouts", timeouts}, {"incomplete_captures", incomplete},
                       {"max_intercapture_gap_s", max_gap},
                       {"tail_since_last_capture_s", std::chrono::duration<double>(Clock::now()-last).count()},
                       {"passed_duration", reason == "DURATION_COMPLETE"}});
        code = reason == "DURATION_COMPLETE" ? 0 : 1;
    } catch (const std::exception& error) {
        report["error"] = error.what();
        code = 2;
    }
    if (retained_capture) k4a_capture_release(retained_capture);
    imu_running = false;
    if (imu.joinable()) imu.join();
    if (imu_started) k4a_device_stop_imu(device);
    if (cameras_started) k4a_device_stop_cameras(device);
    if (transformation) k4a_transformation_destroy(transformation);
    if (device) k4a_device_close(device);
    report["imu_samples"] = imu_samples.load();
    report["exit_code"] = code;
    std::ofstream(prefix + ".json") << report.dump(2) << '\n';
    std::cout << report.dump(2) << std::endl;
    return code;
}
