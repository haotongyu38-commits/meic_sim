// 生成 MEIC v1 Telemetry/Feedback 的黄金字节向量，与 Python mcu.py 互验。
// 编译：g++ -std=c++17 -I <nvwa_common>/include golden_encode.cpp -o golden_encode
#include <nvwa_common/serial_protocol.hpp>
#include <cstdio>
#include <vector>

using namespace nvwa::serial;

int main() {
    Telemetry t;
    t.sequence = 0x01020304u;
    t.stamp_ms = 0x10203040u;
    t.valid = ODOM | CMD_VEL | CUBOID;
    t.vx = 0.5f; t.vy = -0.25f; t.wz = 0.125f;
    t.odom = {1.0f, 2.0f, 0.32f, 0.5f};
    t.cuboid = {0.1f, -0.2f, 0.3f, 1.0f};
    t.cuboid_class = 1;
    t.cuboid_quality = 2;
    t.detection_index = 7;
    t.cuboid_confidence = 0.95f;
    t.logo = {0.0f, 0.0f, 0.0f, 0.0f};
    t.localization_state = 3;
    t.mission_state = 1;
    t.reserved = 0;
    t.position_std_m = 0.02f;
    t.yaw_std_rad = 0.03f;
    t.target = {-2.1f, 0.5f, 0.6f, -1.57f};
    t.target_id = 42u;
    t.controller_command_sequence = 9u;
    t.controller_operation = 1;
    t.controller_tower_id = 2;
    t.controller_reserved = 0;
    for (int i = 0; i < kTowerCount; ++i) {
        t.towers[i].site_id = static_cast<uint8_t>(i);
        t.towers[i].observation_valid = 1;
        t.towers[i].layer_count = static_cast<uint8_t>(i % 3);
        t.towers[i].top_direction = static_cast<uint8_t>(1 + (i % 4));
        t.towers[i].version = static_cast<uint32_t>(100 + i);
        t.towers[i].confidence = 0.5f + 0.05f * i;
        t.towers[i].pose = {static_cast<float>(i), static_cast<float>(-i), 0.6f, 0.0f};
    }
    auto bytes = encode(t);
    std::printf("TELEMETRY_SIZE=%zu\n", bytes.size());
    for (unsigned char b : bytes) std::printf("%02x", b);
    std::printf("\n");

    Feedback f;
    f.sequence = 9u; f.operation = 1; f.command_received = 1;
    f.actuator_stopped = 1; f.controller_healthy = 1;
    f.operation_completed = 1; f.physical_result_verified = 1; f.fault_code = 0;
    auto fb = encode(f);
    std::printf("FEEDBACK_SIZE=%zu\n", fb.size());
    for (unsigned char b : fb) std::printf("%02x", b);
    std::printf("\n");
    return 0;
}
