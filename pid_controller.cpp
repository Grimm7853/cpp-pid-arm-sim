#include <iostream>
#include <fstream>
#include <cmath>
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

class PIDController {
private:
    double kp_, ki_, kd_, kg_;
    double integral_ = 0.0;
    double prev_error_ = 0.0;
    bool first_run_ = true;

public:
    PIDController(double kp, double ki, double kd, double kg) : kp_(kp), ki_(ki), kd_(kd), kg_(kg) {}

    double calculate(double setpoint, double measurement, double dt) {
        double error = setpoint - measurement;

        // Integral with anti-windup clamping
        integral_ += error * dt;
        integral_ = std::max(-15.0, std::min(15.0, integral_));

        // Derivative (skip spike on first step)
        double derivative = first_run_ ? 0.0 : (error - prev_error_) / dt;
        first_run_ = false;
        prev_error_ = error;

        // Gravity feedforward compensation (angle converted from deg to rad)
        double angle_rad = measurement * (M_PI / 180.0); // <-- ADDED
        double gravity_ff = kg_ * std::cos(angle_rad);   // <-- ADDED

        return (kp_ * error) + (ki_ * integral_) + (kd_ * derivative) + gravity_ff;
    }
};

int main() {
    // 1. Setup UDP Socket targeting Port 8080
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in plant_addr{};
    plant_addr.sin_family = AF_INET;
    plant_addr.sin_port = htons(8080);
    inet_pton(AF_INET, "127.0.0.1", &plant_addr.sin_addr);

    // 2. Tune your PID gains here! (Intentionally imperfect starting values)
    PIDController pid(1.0, 0.2, 0.1, 4.5);
    double target_angle_deg = 60.0; // Goal: Hold arm at 60 degrees

    std::ofstream log("flight_data.csv");
    log << "time,target,measured,true_angle,voltage\n";

    // Send initial 0V packet to wake up the plant
    CommandPacket init_cmd{0.0};
    sendto(sockfd, &init_cmd, sizeof(init_cmd), 0, (struct sockaddr*)&plant_addr, sizeof(plant_addr));

    TelemetryPacket telem{};
    double last_time = 0.0;

    std::cout << "[CONTROLLER] Connected. Driving arm to " << target_angle_deg << " deg...\n";

    while (true) {
        ssize_t bytes = recvfrom(sockfd, &telem, sizeof(telem), 0, nullptr, nullptr);
        if (bytes <= 0) break;

        double dt = telem.timestamp - last_time;
        if (dt <= 0.0) dt = 0.01;
        last_time = telem.timestamp;

        // Compute PID voltage
        double output_voltage = pid.calculate(target_angle_deg, telem.measured_angle_deg, dt);

        // Send voltage command over UDP
        CommandPacket cmd{output_voltage};
        sendto(sockfd, &cmd, sizeof(cmd), 0, (struct sockaddr*)&plant_addr, sizeof(plant_addr));

        // Log data for plotting
        log << telem.timestamp << "," << target_angle_deg << ","
            << telem.measured_angle_deg << "," << telem.true_angle_deg << ","
            << output_voltage << "\n";

        if (telem.timestamp >= 9.98) break;
    }

    std::cout << "[CONTROLLER] Done! Saved telemetry to flight_data.csv\n";
    log.close();
    close(sockfd);
    return 0;
}
