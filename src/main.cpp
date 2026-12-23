#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {

volatile std::sig_atomic_t g_running = 1;

void handle_signal(int) {
    g_running = 0;
}

struct Plant {
    double angle = 0.0;        // degrees
    double rate = 0.0;         // deg/s
    double inertia = 1.0;
    double damping = 0.1;

    void step(double torque, double dt) {
        double accel = (torque - damping * rate) / inertia;
        rate += accel * dt;
        angle += rate * dt;
    }
};

struct PidController {
    double kp = 8.0;
    double ki = 0.5;
    double kd = 6.0;
    double max_torque = 100.0;
    double integral = 0.0;

    double compute(double target, double angle, double rate, double dt) {
        double error = target - angle;
        integral = std::clamp(integral + error * dt, -50.0, 50.0);
        double derivative = -rate;  // Derivative on measurement avoids step kick
        double output = kp * error + ki * integral + kd * derivative;
        return std::clamp(output, -max_torque, max_torque);
    }
};

int create_udp_socket(uint16_t port) {
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (fd < 0) return -1;

    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

int create_periodic_timer_ms(int period_ms) {
    int tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd < 0) return -1;

    itimerspec ts{};
    ts.it_interval.tv_sec = period_ms / 1000;
    ts.it_interval.tv_nsec = (period_ms % 1000) * 1'000'000L;
    ts.it_value = ts.it_interval;

    if (timerfd_settime(tfd, 0, &ts, nullptr) < 0) {
        close(tfd);
        return -1;
    }
    return tfd;
}

}  // namespace

int main() {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    constexpr int kPeriodMs = 10;  // 100 Hz
    constexpr double kDt = 0.01;
    constexpr uint16_t kPort = 9000;

    int sock = create_udp_socket(kPort);
    int tfd = create_periodic_timer_ms(kPeriodMs);
    if (sock < 0 || tfd < 0) {
        std::cerr << "Failed to initialize socket or timerfd\n";
        return 1;
    }

    Plant plant;
    PidController pid;
    double target_angle = 0.0;
    double last_torque = 0.0;
    long long last_jitter_us = 0;

    auto next_expected = std::chrono::steady_clock::now() + std::chrono::milliseconds(kPeriodMs);

    std::cout << "pid_daemon listening on 127.0.0.1:" << kPort << " at 100 Hz\n";

    while (g_running) {
        uint64_t expirations = 0;
        ssize_t nread = read(tfd, &expirations, sizeof(expirations));
        if (nread != sizeof(expirations)) {
            if (errno == EINTR) continue;
            break;
        }

        auto now = std::chrono::steady_clock::now();
        last_jitter_us = std::chrono::duration_cast<std::chrono::microseconds>(now - next_expected).count();
        next_expected += std::chrono::milliseconds(kPeriodMs * static_cast<long long>(expirations));

        // Drain all pending UDP packets without blocking the control loop
        char buf[256];
        sockaddr_in client{};
        socklen_t client_len = sizeof(client);

        while (true) {
            ssize_t len = recvfrom(sock, buf, sizeof(buf) - 1, 0,
                                   reinterpret_cast<sockaddr*>(&client), &client_len);
            if (len < 0) break;  // EAGAIN / EWOULDBLOCK

            buf[len] = '\0';
            std::string msg(buf, static_cast<size_t>(len));
            std::istringstream iss(msg);
            std::string cmd;
            iss >> cmd;

            if (cmd == "TELEM") {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(3)
                    << plant.angle << "," << plant.rate << ","
                    << last_torque << "," << last_jitter_us << "\n";
                std::string reply = oss.str();
                sendto(sock, reply.data(), reply.size(), 0,
                       reinterpret_cast<sockaddr*>(&client), client_len);
            } else if (cmd == "TARGET") {
                double val = 0.0;
                std::string extra;
                if ((iss >> val) && !(iss >> extra) && std::isfinite(val)) {
                    target_angle = std::clamp(val, -180.0, 180.0);
                    const char* ok = "OK\n";
                    sendto(sock, ok, std::strlen(ok), 0,
                           reinterpret_cast<sockaddr*>(&client), client_len);
                } else {
                    const char* err = "ERR\n";
                    sendto(sock, err, std::strlen(err), 0,
                           reinterpret_cast<sockaddr*>(&client), client_len);
                }
            }
            // Unknown or malformed packets are safely ignored
        }

        // Execute closed-loop control step
        last_torque = pid.compute(target_angle, plant.angle, plant.rate, kDt);
        plant.step(last_torque, kDt);
    }

    close(tfd);
    close(sock);
    return 0;
}