#include "FusionEngine.h"
#include "SensorReader.h"
#include <iostream>
#include <thread>
#include <string>
#include <atomic>

int main(int argc, char* argv[]) {
    std::string data_dir   = "data";
    std::string output     = "output/fused.csv";
    bool real_time         = false;

    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--real-time")
            real_time = true;
        else if (arg.rfind("--data=", 0) == 0)
            data_dir = arg.substr(7);
        else if (arg.rfind("--output=", 0) == 0)
            output = arg.substr(9);
        else if (arg == "--help") {
            std::cout << "Usage: sensor_fusion [--real-time] [--data=DIR] [--output=FILE]\n";
            return 0;
        }
    }

    std::cout << "=== Sensor Fusion Demo ===\n";
    std::cout << "Data dir : " << data_dir << "\n";
    std::cout << "Output   : " << output   << "\n";
    std::cout << "Real-time: " << (real_time ? "yes" : "no") << "\n\n";

    // Set up the fusion engine (runs on its own thread)
    FusionEngine engine(output);

    // Create one reader per sensor — each reader pushes to the engine
    SensorReader camera(
        data_dir + "/camera.csv", SensorType::CAMERA,
        [&engine](Detection d) { engine.add_detection(std::move(d)); },
        real_time);

    SensorReader radar(
        data_dir + "/radar.csv", SensorType::RADAR,
        [&engine](Detection d) { engine.add_detection(std::move(d)); },
        real_time);

    SensorReader ultrasonic(
        data_dir + "/ultrasonic.csv", SensorType::ULTRASONIC,
        [&engine](Detection d) { engine.add_detection(std::move(d)); },
        real_time);

    // Launch threads: 3 sensor producers + 1 fusion consumer
    std::thread t_fusion([&engine] { engine.run(); });
    std::thread t_cam([&camera]    { camera.run(); });
    std::thread t_rad([&radar]     { radar.run(); });
    std::thread t_ult([&ultrasonic]{ ultrasonic.run(); });

    // Wait for all sensor threads to finish producing
    t_cam.join();
    t_rad.join();
    t_ult.join();

    // Signal the fusion thread to drain and exit
    engine.stop();
    t_fusion.join();

    std::cout << "\nDone!  Plot results with:\n";
    std::cout << "  python tools/plot_results.py\n";

    return 0;
}
