#pragma once
#include "DataTypes.h"
#include <string>
#include <functional>

// Reads a sensor CSV file and feeds detections to the fusion engine
// via a callback.  Meant to run on its own thread (the run() method
// is the thread entry point).
//
// CSV column layouts expected:
//   CAMERA / ULTRASONIC:  timestamp, object_id, x, y
//   RADAR:                timestamp, object_id, x, y, vx, vy

class SensorReader {
public:
    // callback is called once per detection (from the reader's thread)
    // If real_time == true, the reader sleeps between rows to simulate
    // real sensor timing; otherwise it pushes as fast as possible.
    SensorReader(const std::string& csv_path,
                 SensorType type,
                 std::function<void(Detection)> callback,
                 bool real_time = false);

    void run();   // thread entry point

private:
    std::string                   path_;
    SensorType                    type_;
    std::function<void(Detection)> callback_;
    bool                          real_time_;
};
