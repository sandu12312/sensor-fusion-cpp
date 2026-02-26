#include "KalmanTracker.h"
#include "DataAssociation.h"
#include "FusionEngine.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

// ---------------------------------------------------------------------------
// Minimal test framework — no external dependencies
// ---------------------------------------------------------------------------

static int g_pass = 0;
static int g_fail = 0;

#define ASSERT(cond, msg)                                          \
    do {                                                           \
        if (cond) {                                                \
            g_pass++;                                              \
        } else {                                                   \
            g_fail++;                                              \
            std::cerr << "  FAIL: " << msg << "\n"                \
                      << "        at " << __FILE__                 \
                      << ":" << __LINE__ << "\n";                  \
        }                                                          \
    } while (0)

#define ASSERT_NEAR(a, b, eps, msg) \
    ASSERT(std::abs((a) - (b)) < (eps), msg)

#define RUN_TEST(name)                           \
    do {                                         \
        std::cout << "[ " #name " ] ... ";       \
        test_##name();                           \
        std::cout << "ok\n";                     \
    } while (0)

// ---------------------------------------------------------------------------
// Test 1: KalmanTracker — predict moves the state correctly
// ---------------------------------------------------------------------------
static void test_predict_constant_velocity() {
    KalmanTracker::next_id = 0;
    KalmanTracker t(0.0, 0.0, 0.0);

    // Inject a known velocity via a velocity update
    t.update_velocity(2.0, 1.0, 0.01, 0.0);

    // After predicting 1 second the expected position is (2, 1)
    t.predict(1.0);
    ASSERT_NEAR(t.px(), 2.0, 0.1, "px after predict");
    ASSERT_NEAR(t.py(), 1.0, 0.1, "py after predict");
    ASSERT_NEAR(t.vx(), 2.0, 0.1, "vx unchanged after predict");
}

// ---------------------------------------------------------------------------
// Test 2: KalmanTracker — converges to true position given repeated measurements
// ---------------------------------------------------------------------------
static void test_kalman_convergence() {
    KalmanTracker::next_id = 0;
    KalmanTracker t(0.0, 0.0, 0.0);

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 1.0);  // 1-metre std

    const double TRUE_X = 5.0, TRUE_Y = 3.0;
    const int N = 50;

    for (int i = 0; i < N; i++) {
        double ts = 0.1 * i;
        t.predict(0.1);
        t.update_position(TRUE_X + noise(rng), TRUE_Y + noise(rng), 1.0, ts);
    }

    // After 50 updates the filter should be within 0.5 m of the truth
    ASSERT_NEAR(t.px(), TRUE_X, 0.5, "convergence px");
    ASSERT_NEAR(t.py(), TRUE_Y, 0.5, "convergence py");
}

// ---------------------------------------------------------------------------
// Test 3: DataAssociation — correct track is matched
// ---------------------------------------------------------------------------
static void test_data_association() {
    KalmanTracker::next_id = 0;
    std::vector<KalmanTracker> tracks;
    tracks.emplace_back(0.0,  0.0, 0.0);   // track 0 near origin
    tracks.emplace_back(20.0, 0.0, 0.0);   // track 1 far away

    DataAssociation assoc(5.0);

    Detection d{};
    d.timestamp = 0.0;
    d.x = 0.5;
    d.y = 0.5;

    int idx = assoc.find_best_match(d, tracks);
    ASSERT(idx == 0, "should match track 0 (nearest)");

    d.x = 19.5; d.y = 0.2;
    idx = assoc.find_best_match(d, tracks);
    ASSERT(idx == 1, "should match track 1 (nearest)");

    // Detection far from both tracks — should return -1
    d.x = 50.0; d.y = 50.0;
    idx = assoc.find_best_match(d, tracks);
    ASSERT(idx == -1, "no match outside gate");
}

// ---------------------------------------------------------------------------
// Test 4: Fusion reduces RMSE compared to each individual sensor
// ---------------------------------------------------------------------------
static void test_fusion_improves_accuracy() {
    // Simulate a single object moving along x at 2 m/s for 5 seconds (50 steps)
    const double TRUE_VX = 2.0, TRUE_VY = 0.0;
    const double DT      = 0.1;
    const int    N       = 50;

    // Sensor noise (std deviations)
    const double STD_CAM  = 0.30;
    const double STD_RAD  = 0.80;
    const double STD_ULTR = 1.50;

    std::mt19937 rng(7);
    std::normal_distribution<double> n_cam (0, STD_CAM );
    std::normal_distribution<double> n_rad (0, STD_RAD );
    std::normal_distribution<double> n_ultr(0, STD_ULTR);

    // Camera-only Kalman filter
    KalmanTracker::next_id = 0;
    KalmanTracker cam_only(0.0, 0.0, 0.0);
    cam_only.update_position(0.0, 0.0, STD_CAM, 0.0);

    // Radar-only Kalman filter
    KalmanTracker::next_id = 0;
    KalmanTracker rad_only(0.0, 0.0, 0.0);
    rad_only.update_position(0.0, 0.0, STD_RAD, 0.0);

    // Ultrasonic-only Kalman filter
    KalmanTracker::next_id = 0;
    KalmanTracker ult_only(0.0, 0.0, 0.0);
    ult_only.update_position(0.0, 0.0, STD_ULTR, 0.0);

    // Fused Kalman filter (all three sensors)
    KalmanTracker::next_id = 0;
    KalmanTracker fused(0.0, 0.0, 0.0);
    fused.update_position(0.0, 0.0, STD_CAM, 0.0);

    double err_cam = 0, err_rad = 0, err_ult = 0, err_fused = 0;

    for (int i = 1; i <= N; i++) {
        double ts   = i * DT;
        double true_x = TRUE_VX * ts;
        double true_y = TRUE_VY * ts;

        // Noisy measurements
        double z_cam_x  = true_x + n_cam(rng),  z_cam_y  = true_y + n_cam(rng);
        double z_rad_x  = true_x + n_rad(rng),  z_rad_y  = true_y + n_rad(rng);
        double z_ult_x  = true_x + n_ultr(rng), z_ult_y  = true_y + n_ultr(rng);

        // Camera-only
        cam_only.predict(DT);
        cam_only.update_position(z_cam_x, z_cam_y, STD_CAM, ts);

        // Radar-only (5 Hz → update every other step)
        rad_only.predict(DT);
        if (i % 2 == 0)
            rad_only.update_position(z_rad_x, z_rad_y, STD_RAD, ts);

        // Ultrasonic-only (5 Hz)
        ult_only.predict(DT);
        if (i % 2 == 0)
            ult_only.update_position(z_ult_x, z_ult_y, STD_ULTR, ts);

        // Fused — camera every step, radar + ultrasonic every 2 steps
        fused.predict(DT);
        fused.update_position(z_cam_x, z_cam_y, STD_CAM, ts);
        if (i % 2 == 0) {
            fused.update_position(z_rad_x, z_rad_y, STD_RAD, ts);
            fused.update_position(z_ult_x, z_ult_y, STD_ULTR, ts);
        }

        // Accumulate squared error in position
        auto sq_err = [&](const KalmanTracker& t) {
            double ex = t.px() - true_x;
            double ey = t.py() - true_y;
            return ex * ex + ey * ey;
        };
        err_cam   += sq_err(cam_only);
        err_rad   += sq_err(rad_only);
        err_ult   += sq_err(ult_only);
        err_fused += sq_err(fused);
    }

    double rmse_cam   = std::sqrt(err_cam   / N);
    double rmse_rad   = std::sqrt(err_rad   / N);
    double rmse_ult   = std::sqrt(err_ult   / N);
    double rmse_fused = std::sqrt(err_fused / N);

    std::cout << "\n  RMSE  camera   : " << rmse_cam   << " m\n";
    std::cout << "  RMSE  radar    : " << rmse_rad   << " m\n";
    std::cout << "  RMSE  ultrasonic: " << rmse_ult  << " m\n";
    std::cout << "  RMSE  fused    : " << rmse_fused << " m\n";

    double min_single = std::min({rmse_cam, rmse_rad, rmse_ult});
    ASSERT(rmse_fused < min_single,
           "fused RMSE should be lower than best single-sensor RMSE");
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main() {
    std::cout << "Running sensor-fusion tests...\n\n";

    RUN_TEST(predict_constant_velocity);
    RUN_TEST(kalman_convergence);
    RUN_TEST(data_association);
    RUN_TEST(fusion_improves_accuracy);

    std::cout << "\n--------------------------\n";
    std::cout << "Passed: " << g_pass << "\n";
    if (g_fail > 0)
        std::cout << "Failed: " << g_fail << "  <---\n";
    else
        std::cout << "All tests passed!\n";

    return g_fail > 0 ? 1 : 0;
}
