#pragma once
#include <string>

enum class SensorType { CAMERA, RADAR, ULTRASONIC };

inline std::string sensor_name(SensorType s) {
    switch (s) {
        case SensorType::CAMERA:     return "CAMERA";
        case SensorType::RADAR:      return "RADAR";
        case SensorType::ULTRASONIC: return "ULTRASONIC";
    }
    return "UNKNOWN";
}

// A single detection from one sensor at one timestamp
struct Detection {
    double timestamp;       // seconds
    SensorType sensor;
    double x, y;            // position [m]
    double vx, vy;          // velocity [m/s] — only valid when has_velocity == true
    bool has_velocity;
    int object_id;          // ground-truth label (used for evaluation only)
};

// One row written to the fused output CSV
struct FusedOutput {
    double timestamp;
    int track_id;
    double x, y;
    double vx, vy;
    int hits;               // how many sensor updates the track has received
};
