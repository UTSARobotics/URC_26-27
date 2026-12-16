// Build:
// g++ -O3 -std=c++17 mujoco_physics_bridge.cpp -I/path/to/mujoco/include -L/path/to/mujoco/lib -lmujoco -lpthread -lrt -o mujoco_physics_bridge

#include <mujoco/mujoco.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

constexpr const char* SHM_NAME = "/urc_sim_shm";
constexpr int QUAD_PORT = 9002;
constexpr int ROVER_PORT = 9012;
constexpr int MAX_QPOS = 128;
constexpr int MAX_QVEL = 128;

// Shared Memory Layout (must match ctypes struct in vision_ros_node.py)
struct alignas(64) SharedSimBuffer {
    std::atomic<uint64_t> state_seq;   // Incremented before & after C++ writes state
    std::atomic<uint32_t> running;     // 1 = active, 0 = shutdown
    uint32_t nq;
    uint32_t nv;
    uint32_t _pad0;
    double sim_time;
    double qpos[MAX_QPOS];
    double qvel[MAX_QVEL];

    // Live task scoring computed at physics rate
    double usb_dist_m;
    double switch_rad;
    double rock_bin_dist_m;
    uint8_t usb_inserted;
    uint8_t switch_flipped;
    uint8_t rock_collected;
    uint8_t _pad1[5];

    // Command channel written by Python ROS3 node
    std::atomic<uint64_t> arm_cmd_seq;
    double arm_pose[5];                // [yaw, shoulder, elbow, wrist_pitch, grip_open_m]
};

#pragma pack(push, 1)
struct ServoPacketHeader {
    uint16_t magic;
    uint16_t frame_rate;
    uint32_t frame_count;
};
#pragma pack(pop)

static std::atomic<bool> g_keep_running{true};
void signal_handler(int) { g_keep_running.store(false); }

int create_nonblocking_udp(int port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return -1;
    }
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);

    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        perror("bind");
        close(fd);
        return -1;
    }
    return fd;
}

bool unpack_pwms(const uint8_t* buf, ssize_t len, uint16_t* out_pwms, int& out_count) {
    if (len < static_cast<ssize_t>(sizeof(ServoPacketHeader))) return false;
    ServoPacketHeader hdr{};
    std::memcpy(&hdr, buf, sizeof(hdr));

    if (hdr.magic == 18458 && len >= 40) {
        out_count = 16;
    } else if (hdr.magic == 29569 && len >= 72) {
        out_count = 32;
    } else {
        return false;
    }
    std::memcpy(out_pwms, buf + sizeof(ServoPacketHeader), out_count * sizeof(uint16_t));
    return true;
}

void apply_quad_pwm(const uint16_t* pwms, int count, mjData* d) {
    int n = std::min(4, count);
    for (int i = 0; i < n; ++i) {
        double thrust = (static_cast<double>(pwms[i]) - 1000.0) / 1000.0;
        d->ctrl[i] = std::clamp(thrust, 0.0, 1.0);
    }
}

void apply_rover_pwm(const uint16_t* pwms, int count, mjData* d) {
    if (count < 3) return;
    double raw_left  = (pwms[0] >= 1050) ? pwms[0] : 1500.0;
    double raw_right = (pwms[2] >= 1050) ? pwms[2] : 1500.0;

    double left_cmd  = std::clamp((raw_left  - 1500.0) / 400.0, -1.0, 1.0);
    double right_cmd = std::clamp((raw_right - 1500.0) / 400.0, -1.0, 1.0);

    if (std::abs(left_cmd)  < 0.03) left_cmd  = 0.0;
    if (std::abs(right_cmd) < 0.03) right_cmd = 0.0;

    d->ctrl[4] = left_cmd;   // motor_fl
    d->ctrl[5] = right_cmd;  // motor_fr
    d->ctrl[6] = left_cmd;   // motor_rl
    d->ctrl[7] = right_cmd;  // motor_rr
}


void apply_arm_pose(mjData* d, const double pose[5]) {
    d->ctrl[8]  = std::clamp(pose[0], -2.6, 2.6);
    d->ctrl[9]  = std::clamp(pose[1], -1.4, 1.4);
    d->ctrl[10] = std::clamp(pose[2], -2.2, 2.2);
    d->ctrl[11] = std::clamp(pose[3], -1.8, 1.8);
    double grip = std::clamp(pose[4], 0.0, 0.035);
    d->ctrl[12] = grip;
    d->ctrl[13] = grip;
}

int build_sensor_json(char* out, size_t max_len, const mjModel* m, const mjData* d,
                      int body_id, int qvel_adr, int gyro_adr, int accel_adr) {
    // MuJoCo ENU -> ArduPilot NED
    const mjtNum* pos = d->xpos + 3 * body_id;
    const mjtNum* vel = d->qvel + qvel_adr;
    double pn = pos[1], pe = pos[0], pd = -pos[2];
    double vn = vel[1], ve = vel[0], vd = -vel[2];

    // MuJoCo FLU -> ArduPilot FRD
    const mjtNum* gyro = d->sensordata + gyro_adr;
    const mjtNum* accel = d->sensordata + accel_adr;
    double gx = gyro[0], gy = -gyro[1], gz = -gyro[2];
    double ax = accel[0], ay = -accel[1], az = -accel[2];

    // R_ned_frd = ENU_TO_NED * R_world_body * FLU_TO_FRD
    const mjtNum* R = d->xmat + 9 * body_id;
    mjtNum R_ned[9] = {
         R[3], -R[4], -R[5],
         R[0], -R[1], -R[2],
        -R[6],  R[7],  R[8]
    };

    mjtNum q[4];
    mju_mat2Quat(q, R_ned);  // Returns [w, x, y, z]

    return std::snprintf(
        out, max_len,
        "{\"timestamp\":%.6f,\"imu\":{\"gyro\":[%.6f,%.6f,%.6f],\"accel_body\":[%.6f,%.6f,%.6f]},"
        "\"position\":[%.6f,%.6f,%.6f],\"velocity\":[%.6f,%.6f,%.6f],"
        "\"quaternion\":[%.6f,%.6f,%.6f,%.6f]}\n",
        d->time, gx, gy, gz, ax, ay, az, pn, pe, pd, vn, ve, vd,
        q[0], q[1], q[2], q[3]);
}

double site_dist(const mjData* d, int s1, int s2) {
    if (s1 < 0 || s2 < 0) return 999.0;
    const mjtNum* p1 = d->site_xpos + 3 * s1;
    const mjtNum* p2 = d->site_xpos + 3 * s2;
    double dx = p1[0] - p2[0];
    double dy = p1[1] - p2[1];
    double dz = p1[2] - p2[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

int main(int argc, char** argv) {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    const char* xml_path = (argc > 1) ? argv[1] : "combined_world.xml";
    char error[1024] = {0};
    mjModel* m = mj_loadXML(xml_path, nullptr, error, sizeof(error));
    if (!m) {
        std::fprintf(stderr, "Failed to load %s: %s\n", xml_path, error);
        return 1;
    }
    if (m->nq > MAX_QPOS || m->nv > MAX_QVEL) {
        std::fprintf(stderr, "Model nq/nv exceeds shared memory buffer size.\n");
        mj_deleteModel(m);
        return 1;
    }
    mjData* d = mj_makeData(m);

    // Setup POSIX Shared Memory
    shm_unlink(SHM_NAME);
    int shm_fd = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (shm_fd < 0 || ftruncate(shm_fd, sizeof(SharedSimBuffer)) < 0) {
        perror("shm_open/ftruncate");
        return 1;
    }
    auto* shm = static_cast<SharedSimBuffer*>(
        mmap(nullptr, sizeof(SharedSimBuffer), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0));
    std::memset(shm, 0, sizeof(SharedSimBuffer));
    shm->nq = m->nq;
    shm->nv = m->nv;
    shm->running.store(1);

    // Stow arm and settle initial floor contact forces before packet 1
    double home_pose[5] = {0.0, -0.85, 1.45, -0.60, 0.030};
    std::memcpy(shm->arm_pose, home_pose, sizeof(home_pose));
    apply_arm_pose(d, home_pose);
    for (int i = 0; i < 250; ++i) {
        mj_step(m, d);
    }
    d->time = 0.0;

    // Cache IDs
    int quad_body = mj_name2id(m, mjOBJ_BODY, "quadcopter");
    int rover_body = mj_name2id(m, mjOBJ_BODY, "rover");
    int quad_qvel_adr = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "quad_root")];
    int rover_qvel_adr = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "rover_root")];

    int quad_gyro_adr = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "quad_gyro")];
    int quad_accel_adr = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "quad_accel")];
    int rover_gyro_adr = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "rover_gyro")];
    int rover_accel_adr = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "rover_accel")];

    int s_usb_tip = mj_name2id(m, mjOBJ_SITE, "usb_tip_site");
    int s_usb_port = mj_name2id(m, mjOBJ_SITE, "usb_port_site");
    int s_rock = mj_name2id(m, mjOBJ_SITE, "rock_center_site");
    int s_bin = mj_name2id(m, mjOBJ_SITE, "sample_bin_site");
    int switch_jnt = mj_name2id(m, mjOBJ_JOINT, "panel_switch_joint");
    int switch_qpos_adr = (switch_jnt >= 0) ? m->jnt_qposadr[switch_jnt] : -1;

    int quad_fd = create_nonblocking_udp(QUAD_PORT);
    int rover_fd = create_nonblocking_udp(ROVER_PORT);
    if (quad_fd < 0 || rover_fd < 0) return 1;

    std::printf("[C++ Bridge] Listening on Quad:%d & Rover:%d | SHM: %s\n",
                QUAD_PORT, ROVER_PORT, SHM_NAME);
    std::fflush(stdout);

    sockaddr_in quad_addr{}, rover_addr{};
    bool has_quad = false, has_rover = false;
    bool quad_ready = false, rover_ready = false;
    uint64_t last_arm_seq = 0;

    uint8_t pkt_buf[2048];
    uint16_t pwms[32];
    char json_buf[1024];

    auto last_shm_sync = std::chrono::steady_clock::now();
    uint64_t step_counter = 0;
    double last_report_sim = 0.0;
    auto last_report_wall = std::chrono::steady_clock::now();

    while (g_keep_running.load()) {
        // Check for new arm pose commands from Python ROS3 node
        uint64_t cur_arm_seq = shm->arm_cmd_seq.load(std::memory_order_acquire);
        if (cur_arm_seq != last_arm_seq) {
            last_arm_seq = cur_arm_seq;
            apply_arm_pose(d, shm->arm_pose);
        }

        bool any_ready = quad_ready || rover_ready;
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(quad_fd, &rfds);
        FD_SET(rover_fd, &rfds);
        int max_fd = std::max(quad_fd, rover_fd) + 1;
        timeval tv{0, any_ready ? 10 : 100};  // 10 us if waiting for 2nd vehicle, 100 us if idle


        int ret = select(max_fd, &rfds, nullptr, nullptr, &tv);
        if (ret > 0) {
            if (FD_ISSET(quad_fd, &rfds)) {
                while (true) {
                    sockaddr_in src{};
                    socklen_t slen = sizeof(src);
                    ssize_t n = recvfrom(quad_fd, pkt_buf, sizeof(pkt_buf), 0,
                                         reinterpret_cast<sockaddr*>(&src), &slen);
                    if (n <= 0) break;
                    int count = 0;
                    if (unpack_pwms(pkt_buf, n, pwms, count)) {
                        apply_quad_pwm(pwms, count, d);
                        quad_addr = src;
                        has_quad = true;
                        quad_ready = true;
                    }
                }
            }
            if (FD_ISSET(rover_fd, &rfds)) {
                while (true) {
                    sockaddr_in src{};
                    socklen_t slen = sizeof(src);
                    ssize_t n = recvfrom(rover_fd, pkt_buf, sizeof(pkt_buf), 0,
                                         reinterpret_cast<sockaddr*>(&src), &slen);
                    if (n <= 0) break;
                    int count = 0;
                    if (unpack_pwms(pkt_buf, n, pwms, count)) {
                        apply_rover_pwm(pwms, count, d);
                        rover_addr = src;
                        has_rover = true;
                        rover_ready = true;
                    }
                }
            }
        }

        bool can_step = (quad_ready && rover_ready) ||
                        (quad_ready && !has_rover) ||
                        (rover_ready && !has_quad);

        if (can_step) {
            mj_step(m, d);
            step_counter++;

            if (quad_ready && has_quad) {
                int len = build_sensor_json(json_buf, sizeof(json_buf), m, d,
                                            quad_body, quad_qvel_adr, quad_gyro_adr, quad_accel_adr);
                sendto(quad_fd, json_buf, len, 0,
                       reinterpret_cast<sockaddr*>(&quad_addr), sizeof(quad_addr));
                quad_ready = false;
            }
            if (rover_ready && has_rover) {
                int len = build_sensor_json(json_buf, sizeof(json_buf), m, d,
                                            rover_body, rover_qvel_adr, rover_gyro_adr, rover_accel_adr);
                sendto(rover_fd, json_buf, len, 0,
                       reinterpret_cast<sockaddr*>(&rover_addr), sizeof(rover_addr));
                rover_ready = false;
            }
        }

        // Publish state & task metrics to POSIX shared memory at ~60 Hz
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_shm_sync).count() >= 16) {
            last_shm_sync = now;

            double usb_d = site_dist(d, s_usb_tip, s_usb_port);
            double rock_d = site_dist(d, s_rock, s_bin);
            double sw_rad = (switch_qpos_adr >= 0) ? d->qpos[switch_qpos_adr] : 0.0;

            uint64_t seq = shm->state_seq.load(std::memory_order_relaxed);
            shm->state_seq.store(seq + 1, std::memory_order_release);  // Odd = writing

            shm->sim_time = d->time;
            std::memcpy(shm->qpos, d->qpos, m->nq * sizeof(double));
            std::memcpy(shm->qvel, d->qvel, m->nv * sizeof(double));

            shm->usb_dist_m = usb_d;
            shm->usb_inserted = (usb_d < 0.030) ? 1 : 0;
            shm->switch_rad = sw_rad;
            shm->switch_flipped = (std::abs(sw_rad) > 0.35) ? 1 : 0;
            shm->rock_bin_dist_m = rock_d;
            shm->rock_collected = (rock_d < 0.080) ? 1 : 0;

            shm->state_seq.store(seq + 2, std::memory_order_release);  // Even = stable
        }

        auto wall_dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_report_wall).count();
        if (wall_dt_ms >= 2000) {
            double wall_s = wall_dt_ms / 1000.0;
            double sim_dt = d->time - last_report_sim;
            double rtf = sim_dt / wall_s;
            double hz = step_counter / wall_s;
            std::printf("[C++ Physics] sim_t=%.2fs | rate=%.0f Hz | RTF=%.2fx | quad=%d rover=%d\n",
                        d->time, hz, rtf, has_quad ? 1 : 0, has_rover ? 1 : 0);
            std::fflush(stdout);
            step_counter = 0;
            last_report_sim = d->time;
            last_report_wall = now;
        }

    }

    shm->running.store(0);
    close(quad_fd);
    close(rover_fd);
    munmap(shm, sizeof(SharedSimBuffer));
    close(shm_fd);
    shm_unlink(SHM_NAME);
    mj_deleteData(d);
    mj_deleteModel(m);
    std::printf("\n[C++ Bridge] Shutdown complete.\n");
    return 0;
}
