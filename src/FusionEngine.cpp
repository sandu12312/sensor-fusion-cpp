#include "FusionEngine.h"
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <filesystem>

FusionEngine::FusionEngine(const std::string& output_path)
    : associator_(5.0)   // 5-metre gate distance
{
    // Make sure the output directory exists
    auto parent = std::filesystem::path(output_path).parent_path();
    if (!parent.empty())
        std::filesystem::create_directories(parent);

    output_.open(output_path);
    if (!output_.is_open()) {
        std::cerr << "[Fusion] Cannot open output file: " << output_path << "\n";
        return;
    }
    // CSV header
    output_ << "timestamp,track_id,x,y,vx,vy,hits\n";
    std::cout << "[Fusion] Writing results to " << output_path << "\n";
}

FusionEngine::~FusionEngine() {
    if (output_.is_open()) output_.flush();
}

// ------------------------------------------------------------------

void FusionEngine::add_detection(Detection d) {
    queue_.push(std::move(d));
}

void FusionEngine::stop() {
    queue_.set_done();
}

// ------------------------------------------------------------------

void FusionEngine::run() {
    Detection d;
    while (queue_.pop(d))
        process_detection(d);

    if (output_.is_open()) output_.flush();
    std::cout << "[Fusion] Done.  Tracks created: " << KalmanTracker::next_id << "\n";
}

// ------------------------------------------------------------------

void FusionEngine::process_detection(const Detection& d) {
    // Find the closest matching track
    int idx = associator_.find_best_match(d, tracks_);

    if (idx >= 0) {
        // Predict matched track forward to this detection's timestamp
        double dt = d.timestamp - tracks_[idx].last_update_time;
        if (dt > 0.0)
            tracks_[idx].predict(dt);

        // Update with the measurement
        double pos_std = noise_for_sensor(d.sensor);
        tracks_[idx].update_position(d.x, d.y, pos_std, d.timestamp);

        if (d.has_velocity)
            tracks_[idx].update_velocity(d.vx, d.vy, RADAR_VEL_STD, d.timestamp);

    } else {
        // No matching track — create a new (tentative) one
        tracks_.emplace_back(d.x, d.y, d.timestamp);
    }

    // Write all confirmed tracks to the output file
    if (output_.is_open()) {
        for (const auto& t : tracks_)
            if (t.confirmed)
                write_track(d.timestamp, t);
    }

    // Periodically remove tracks that haven't been updated in a while
    remove_dead_tracks(d.timestamp);
}

// ------------------------------------------------------------------

void FusionEngine::write_track(double timestamp, const KalmanTracker& t) {
    output_ << std::fixed << std::setprecision(4)
            << timestamp  << ","
            << t.id       << ","
            << t.px()     << ","
            << t.py()     << ","
            << t.vx()     << ","
            << t.vy()     << ","
            << t.hits     << "\n";
}

void FusionEngine::remove_dead_tracks(double now) {
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
            [now](const KalmanTracker& t) {
                return (now - t.last_update_time) > MAX_MISSED_SECONDS;
            }),
        tracks_.end()
    );
}

double FusionEngine::noise_for_sensor(SensorType s) const {
    switch (s) {
        case SensorType::CAMERA:     return CAMERA_POS_STD;
        case SensorType::RADAR:      return RADAR_POS_STD;
        case SensorType::ULTRASONIC: return ULTRASONIC_POS_STD;
    }
    return 1.0;
}
