#include "SensorReader.h"
#include <fstream>
#include <sstream>
#include <vector>
#include <iostream>
#include <thread>
#include <chrono>

SensorReader::SensorReader(const std::string& csv_path,
                           SensorType type,
                           std::function<void(Detection)> callback,
                           bool real_time)
    : path_(csv_path), type_(type),
      callback_(std::move(callback)), real_time_(real_time) {}

// Split a CSV line into fields
static std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ','))
        fields.push_back(field);
    return fields;
}

void SensorReader::run() {
    std::ifstream file(path_);
    if (!file.is_open()) {
        std::cerr << "[" << sensor_name(type_) << "] Cannot open " << path_ << "\n";
        return;
    }

    std::string line;
    // skip header
    std::getline(file, line);

    double prev_timestamp = -1.0;

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        auto fields = split_csv(line);

        Detection d{};
        d.sensor        = type_;
        d.has_velocity  = false;

        try {
            d.timestamp = std::stod(fields.at(0));
            d.object_id = std::stoi(fields.at(1));
            d.x         = std::stod(fields.at(2));
            d.y         = std::stod(fields.at(3));

            if (type_ == SensorType::RADAR && fields.size() >= 6) {
                d.vx           = std::stod(fields.at(4));
                d.vy           = std::stod(fields.at(5));
                d.has_velocity = true;
            }
        } catch (const std::exception& e) {
            std::cerr << "[" << sensor_name(type_) << "] Parse error: " << e.what() << "\n";
            continue;
        }

        // Simulate real-time pacing (scale 1:1 with data timestamps)
        if (real_time_ && prev_timestamp >= 0.0) {
            double delta_s = d.timestamp - prev_timestamp;
            if (delta_s > 0.0) {
                auto sleep_us = static_cast<long long>(delta_s * 1e6);
                std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
            }
        }
        prev_timestamp = d.timestamp;

        callback_(d);
    }
}
