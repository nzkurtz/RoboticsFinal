// Prints the angle and distance of the closest point seen by an RPLiDAR A1M8
// once per second (1 Hz), using the Slamtec RPLiDAR SDK.
//
// Usage: ./closest_point [serial_port] [baudrate]
//        defaults: /dev/ttyUSB0 115200 (the A1M8's baud rate)

#include <cstdio>
#include <cstdlib>
#include <csignal>
#include <chrono>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

using namespace sl;

static volatile sig_atomic_t ctrl_c_pressed = 0;
static void on_sigint(int) { ctrl_c_pressed = 1; }

int main(int argc, char *argv[])
{
    const char *port = argc > 1 ? argv[1] : "/dev/ttyUSB0";
    sl_u32 baud = argc > 2 ? (sl_u32)strtoul(argv[2], nullptr, 10) : 115200;

    ILidarDriver *drv = *createLidarDriver();
    if (!drv) {
        fprintf(stderr, "Failed to create lidar driver\n");
        return 1;
    }

    IChannel *channel = *createSerialPortChannel(port, baud);
    if (!channel || SL_IS_FAIL(drv->connect(channel))) {
        fprintf(stderr, "Cannot connect to lidar on %s at %u baud\n", port, baud);
        delete drv;
        return 1;
    }

    sl_lidar_response_device_health_t health;
    if (SL_IS_OK(drv->getHealth(health)) && health.status == SL_LIDAR_STATUS_ERROR) {
        fprintf(stderr, "Lidar reports an internal error (code %x); power-cycle it\n",
                health.error_code);
        delete drv;
        return 1;
    }

    signal(SIGINT, on_sigint);

    drv->setMotorSpeed();      // default speed
    drv->startScan(0, 1);      // standard scan

    using clock = std::chrono::steady_clock;
    const auto print_period = std::chrono::seconds(1);
    auto next_print = clock::now() + print_period;

    while (!ctrl_c_pressed) {
        sl_lidar_response_measurement_node_hq_t nodes[8192];
        size_t count = sizeof(nodes) / sizeof(nodes[0]);

        if (SL_IS_FAIL(drv->grabScanDataHq(nodes, count)))
            continue;

        float min_dist_mm = 0.0f;
        float min_angle_deg = 0.0f;

        for (size_t i = 0; i < count; ++i) {
            float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
            // A distance of 0 (or quality 0) means no valid return at that angle
            if (dist_mm <= 0.0f || nodes[i].quality == 0)
                continue;
            if (min_dist_mm == 0.0f || dist_mm < min_dist_mm) {
                min_dist_mm = dist_mm;
                min_angle_deg = nodes[i].angle_z_q14 * 90.0f / 16384.0f;
            }
        }

        // Keep scanning continuously, but only report the latest scan once per second
        if (clock::now() < next_print)
            continue;
        next_print += print_period;
        if (next_print < clock::now())
            next_print = clock::now() + print_period;

        if (min_dist_mm > 0.0f)
            printf("Closest point: angle = %7.2f deg, distance = %8.1f mm\n",
                   min_angle_deg, min_dist_mm);
        else
            printf("No valid points in this scan\n");
        fflush(stdout);
    }

    drv->stop();
    drv->setMotorSpeed(0);
    delete drv;
    delete channel;
    return 0;
}
