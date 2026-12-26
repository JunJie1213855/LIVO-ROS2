/*
 * Copyright (C) 2026 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "fusion.h"

#include "lvio/common/logging.h"
#include "lvio/common/timecost.h"

#include <atomic>
#include <csignal>
#include <iostream>
#include <memory>

#include <absl/strings/numbers.h>

void sigintHandler(int sig);
void checkStateThread(std::shared_ptr<Fusion> fusion);

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("pa_lvio");
    auto args = rclcpp::remove_ros_arguments(argc, argv);
    auto config_file = node->declare_parameter<std::string>("config", args.size() > 1 ? args[1] : "");
    if (config_file.empty()) {
        RCLCPP_ERROR(node->get_logger(), "Provide --ros-args -p config:=/path/to/config.yaml");
        rclcpp::shutdown();
        return 1;
    }
    bool logtostderr = node->declare_parameter<bool>("logtostderr", true);
    auto fusion = std::make_shared<Fusion>(node);

    // 退出检测线程
    std::thread check_thread(checkStateThread, fusion);

    // 进入消息循环
    TimeCost timecost;
    try {
        fusion->run(config_file, logtostderr);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(node->get_logger(), "%s", e.what());
        global_finished = true;
        check_thread.join();
        rclcpp::shutdown();
        return 1;
    }
    global_finished = true;
    check_thread.join();
    LOGI << "LVIO process costs " << timecost.costInSecond() << " seconds";

    // 关闭日志
    Logging::shutdownLogging();

    return 0;
}

void sigintHandler(int sig) {
    std::cout << "Terminate by Ctrl+C " << sig << std::endl;
    global_finished = true;
}

void checkStateThread(std::shared_ptr<Fusion> fusion) {
    std::cout << "Check thread is started..." << std::endl;

    auto fusion_ptr = std::move(fusion);
    while (rclcpp::ok() && !global_finished) {
        sleep(1);
    }

    // 退出LVIO处理线程
    fusion_ptr->setFinished();
    std::cout << "LVIO has been shutdown ..." << std::endl;

    // 关闭ROS
    rclcpp::shutdown();
    std::cout << "ROS node has been shutdown ..." << std::endl;
}
