#include <iostream>
#include <cmath>
#include <vector>
#include <signal.h>

#include <mbot_bridge/robot.h>
#include <wall_follower/common/utils.h>

bool ctrl_c_pressed = false;
void ctrlc(int) { ctrl_c_pressed = true; }

int main(int argc, const char *argv[])
{
    signal(SIGINT, ctrlc);
    signal(SIGTERM, ctrlc);

    mbot_bridge::MBot robot;
    std::vector<float> lidar_ranges;
    std::vector<float> lidar_thetas;

    float target_distance = 0.20f;
    float approach_speed = 0.3f;
    float error_tolerance = 0.15f;
    float k_p_gain = 0.10f;
    std::vector<float> z_axis_perp = {0.0f, 0.0f, 1.0f};

    while (true)
    {
        robot.readLidarScan(lidar_ranges, lidar_thetas);

        int min_index = findMinDist(lidar_ranges);
        if (min_index == -1) { continue; }

        float nearest_distance = lidar_ranges[min_index];
        float angle_to_wall = lidar_thetas[min_index];

        std::vector<float> to_wall_vec = {std::cos((double)angle_to_wall) * approach_speed,
                                          std::sin((double)angle_to_wall) * approach_speed,
                                          0.0f};
        std::vector<float> along_wall_vec = crossProduct(to_wall_vec, z_axis_perp);

        float error = target_distance - nearest_distance;
        float corr_speed = k_p_gain * error;

        std::vector<float> correction_vec = {corr_speed * std::cos(angle_to_wall),
                                             corr_speed * std::sin(angle_to_wall),
                                             0.0f};

        float final_vx_along = along_wall_vec[0] - correction_vec[0];
        float final_vy_along = along_wall_vec[1] - correction_vec[1];

        robot.drive(std::ceil(final_vx_along * 100.0) / 100.0,
                    std::ceil(final_vy_along * 100.0) / 100.0,
                    0.0f);

        if (ctrl_c_pressed) break;
    }

    robot.stop();
    return 0;
}