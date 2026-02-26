#pragma once
#include "DataTypes.h"
#include "KalmanTracker.h"
#include "DataAssociation.h"
#include "ThreadSafeQueue.h"
#include <vector>
#include <string>
#include <fstream>
#include <atomic>

// Sensor noise parameters (standard deviations)
static constexpr double CAMERA_POS_STD      = 0.30;  // m
static constexpr double RADAR_POS_STD       = 0.80;  // m
static constexpr double RADAR_VEL_STD       = 0.30;  // m/s
static constexpr double ULTRASONIC_POS_STD  = 1.50;  // m

// Track lifecycle constants
static constexpr int    MIN_HITS_TO_CONFIRM = 3;
static constexpr double MAX_MISSED_SECONDS  = 2.0;

// FusionEngine: consumes detections from a thread-safe queue and
// maintains a set of Kalman-filtered tracks.  Meant to run on its
// own thread (the run() method is the thread entry point).

class FusionEngine {
public:
    explicit FusionEngine(const std::string& output_path);
    ~FusionEngine();

    // Thread-safe: called by sensor reader threads
    void add_detection(Detection d);

    // Fusion thread entry point — processes detections until stop() is called
    void run();

    // Signal the fusion thread to drain and exit
    void stop();

    // Read-only access to current tracks (useful for testing)
    const std::vector<KalmanTracker>& tracks() const { return tracks_; }

private:
    ThreadSafeQueue<Detection> queue_;
    std::vector<KalmanTracker> tracks_;
    DataAssociation            associator_;
    std::ofstream              output_;
    std::atomic<bool>          running_{true};

    void process_detection(const Detection& d);
    void write_track(double timestamp, const KalmanTracker& t);
    void remove_dead_tracks(double now);
    double noise_for_sensor(SensorType s) const;
};
