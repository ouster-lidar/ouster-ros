// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include <chrono>
#include <future>

#include "../src/lidar_packet_handler.h"
#include <ouster/impl/packet_writer.h>

TEST(LidarScanQueueTest, QueuedScanKeepsBothTimestamps) {
    using namespace std::chrono_literals;
    using namespace ouster::sdk::core;
    const auto info = default_sensor_info(LidarMode::_1024x20);
    std::promise<void> queued, checked;
    auto handler = ouster_ros::LidarPacketHandler::create(
        info,
        {[&](const LidarScan& scan, uint64_t sensor_ns, const rclcpp::Time& stamp) {
            if (scan.frame_id == 1) {
                // Hold the consumer until frames 2 and 3 are both queued.
                EXPECT_EQ(queued.get_future().wait_for(5s), std::future_status::ready);
            } else if (scan.frame_id == 2) {
                EXPECT_EQ(sensor_ns, scan.timestamp()[0]);
                EXPECT_EQ(stamp.nanoseconds(), static_cast<int64_t>(scan.timestamp()[0]));
                checked.set_value();
            }
        }},
        "TIME_FROM_INTERNAL_OSC", 0, 0.0f);

    const impl::PacketWriter writer{get_format(info)};
    for (int frame = 1; frame <= 3; ++frame) {
        LidarPacket packet(writer.lidar_packet_size);
        writer.set_frame_id(packet.buf.data(), frame);
        packet.host_timestamp = frame * 50'000'000ULL;
        for (uint32_t col = 0; col < info.format.columns_per_frame;) {
            for (int i = 0; i < writer.columns_per_packet; ++i, ++col) {
                auto* column = writer.nth_col(i, packet.buf.data());
                writer.set_col_measurement_id(column, col);
                writer.set_col_status(column, 1);
                writer.set_col_timestamp(column, packet.host_timestamp + col);
            }
            handler(packet);
        }
    }
    queued.set_value();
    EXPECT_EQ(checked.get_future().wait_for(5s), std::future_status::ready);
}
