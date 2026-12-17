#include <iostream>
#include <cmath>
#include <random>
#include <chrono>
#include <thread>
#include <cstring>
#include <arpa/inet.h>
#include <unistd.h>

struct TelemetryPacket {
    double timestamp;
    double measured_angle_deg;
    double true_angle_deg;
};

struct CommandPacket {
    double voltage;
};

int main() {
    // 1. Setup UDP Socket listening on Port 8080
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in plant_addr{}, ctrl_addr{};
    plant_addr.sin_family = AF_INET;
    plant_addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    plant_addr.sin_port = htons(8080);

    bind(sockfd, (struct sockaddr*)&plant_addr, sizeof(plant_addr));

    // Set 20ms receive timeout so physics keeps running even if controller lags
    timeval tv{0, 20000};
    setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    // 2. Physical Arm Parameters (MKS Units)
    double angle = 0.0;          // radians (0 = horizontal, pi/2 = straight up)
    double angular_vel = 0.0;    // rad/s
    double voltage = 0.0;        // Volts (-12V to +12V)
    const double dt = 0.01;      // 100 Hz physics loop

    const double inertia = 0.05;         // kg*m^2
    const double motor_kt = 0.4;         // Torque constant (Nm/Volt)
    const double gravity_torque = 1.8;   // Max gravity load when horizontal (Nm)
    const double viscous_friction = 0.15;// Damping
    const double stiction_torque = 0.35; // Static friction deadzone (Nm)

    // 3. Random Noise & Disturbance Generators
    std::default_random_engine gen(42);
    std::normal_distribution<double> encoder_noise(0.0, 0.35); // +/- 0.35 deg jitter
    std::uniform_real_distribution<double> random_bump(0.0, 1.0);

    std::cout << "[ARM PLANT] Waiting for PID controller on UDP 127.0.0.1:8080...\n";

    socklen_t addr_len = sizeof(ctrl_addr);
    CommandPacket cmd{};
    // Block until controller sends first handshake packet
    recvfrom(sockfd, &cmd, sizeof(cmd), 0, (struct sockaddr*)&ctrl_addr, &addr_len);
    std::cout << "[ARM PLANT] Controller connected! Starting physics simulation.\n";

    double sim_time = 0.0;
    while (sim_time <= 10.0) { // Run 10-second test
        // Non-blocking check for newest voltage command
        if (recvfrom(sockfd, &cmd, sizeof(cmd), MSG_DONTWAIT, (struct sockaddr*)&ctrl_addr, &addr_len) > 0) {
            voltage = std::max(-12.0, std::min(12.0, cmd.voltage)); // Clamp +/- 12V
        }

        // Calculate Torques
        double motor_torque = motor_kt * voltage;
        double grav = -gravity_torque * std::cos(angle);
        double damping = -viscous_friction * angular_vel;
        double net_torque = motor_torque + grav + damping;

        // Random physical disturbance (like someone tapping the arm at t = 4.0s)
        if (sim_time > 4.0 && sim_time < 4.15) {
            net_torque -= 2.5; // Sudden downward push!
        } else if (random_bump(gen) < 0.01) {
            net_torque += (random_bump(gen) - 0.5) * 1.5; // Occasional micro-snag
        }

        // Apply Stiction (Static Friction)
        if (std::abs(angular_vel) < 0.01 && std::abs(net_torque) < stiction_torque) {
            net_torque = 0.0;
            angular_vel = 0.0;
        }

        // Integrate Physics (Euler method)
        double angular_accel = net_torque / inertia;
        angular_vel += angular_accel * dt;
        angle += angular_vel * dt;

        // Hard mechanical stops at -45 deg and +135 deg
        if (angle < -0.785) { angle = -0.785; angular_vel = 0; }
        if (angle > 2.356)  { angle = 2.356;  angular_vel = 0; }

        // Send noisy sensor reading back to controller
        double true_deg = angle * (180.0 / M_PI);
        TelemetryPacket telem{sim_time, true_deg + encoder_noise(gen), true_deg};
        sendto(sockfd, &telem, sizeof(telem), 0, (struct sockaddr*)&ctrl_addr, addr_len);

        sim_time += dt;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::cout << "[ARM PLANT] Simulation finished.\n";
    close(sockfd);
    return 0;
}
