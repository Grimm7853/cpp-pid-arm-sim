// =============================================================================
// Custom Real-Time PID + Gravity Feedforward GUI for arm_plant.cpp
// Built with Dear ImGui + SDL3 + SDL_Renderer (xrdp-friendly, no extra libs)
//
// How to think about this file if you're new to C++:
//   - "Immediate-mode GUI" (Dear ImGui): Instead of creating buttons once and
//     attaching event callbacks, you re-declare the UI every single frame inside
//     the main loop. If a slider or button is drawn, it returns `true` on the
//     frame the user changed or clicked it.
//   - Two threads run at the same time:
//       1. Main thread: Draws the window, buttons, arm, and graphs (~30 FPS).
//       2. Background thread (RunUdpLoop): Talks to ./arm_plant over UDP at
//          100 Hz so network waiting never freezes the UI.
// =============================================================================

// Third-party GUI & windowing headers
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_sdlrenderer3.h"
#include <SDL3/SDL.h>

// Linux / POSIX networking headers (used for UDP sockets)
#include <arpa/inet.h>   // inet_pton, htons (converting IP strings & port numbers)
#include <sys/socket.h>  // socket, sendto, recvfrom, setsockopt
#include <unistd.h>      // close() for closing the socket file descriptor

// C++ Standard Library headers
#include <algorithm>     // std::clamp, std::max, std::min
#include <atomic>        // std::atomic<T> for lock-free thread-safe variables
#include <cmath>         // std::cos, std::sin, std::abs
#include <cstdio>        // std::printf, std::snprintf (C-style formatted strings)
#include <fstream>       // std::ofstream for writing CSV files to disk
#include <mutex>         // std::mutex and std::lock_guard for thread locking
#include <string>        // std::string
#include <thread>        // std::thread for running the UDP loop in the background
#include <vector>        // std::vector (dynamic array, like a Python list / JS array)

// `constexpr` tells the compiler this constant is fixed at compile time.
constexpr double kPi = 3.14159265358979323846;

// -----------------------------------------------------------------------------
// 1. UDP Packet Definitions (must match arm_plant.cpp byte-for-byte)
//
// In C++, structs lay out their fields sequentially in memory. Both programs
// send raw bytes of these structs over UDP, so field types and order MUST match
// arm_plant.cpp exactly.
// -----------------------------------------------------------------------------
struct TelemetryPacket {
    double timestamp;
    double measured_angle_deg;
    double true_angle_deg;
};

struct CommandPacket {
    double voltage;
};

// One logged data point stored in memory for live plotting and CSV export.
// We use `float` (4 bytes) instead of `double` (8 bytes) because ImGui drawing
// functions expect floats and it halves memory usage.
struct Sample {
    float time;
    float target;
    float measured;
    float true_angle;
    float voltage;
};

// -----------------------------------------------------------------------------
// 2. PID + Gravity Feedforward Controller (from pid_controller.cpp)
// -----------------------------------------------------------------------------
class PIDController {
public:
    // Clears accumulated state when starting a new test or clicking "Reset".
    void reset() {
        integral_ = 0.0;
        prev_error_ = 0.0;
        first_run_ = true;
    }

    // Computes the motor voltage command for one time step `dt` (in seconds).
    double calculate(double setpoint, double measurement, double dt,
                     double kp, double ki, double kd, double kg) {
        double error = setpoint - measurement;

        // Integral term accumulates error over time.
        // std::clamp(val, min, max) keeps the value inside [-15.0, 15.0] to
        // prevent "integral windup" when the arm is stuck or far from target.
        integral_ += error * dt;
        integral_ = std::clamp(integral_, -15.0, 15.0);

        // Derivative term measures how fast error is changing.
        // On the very first step there is no valid previous error, so we output
        // 0.0 to avoid a huge initial spike.
        double derivative = first_run_ ? 0.0 : (error - prev_error_) / dt;
        first_run_ = false;
        prev_error_ = error;

        // Gravity feedforward compensation:
        // Converts degrees to radians because std::cos() expects radians.
        double angle_rad = measurement * (kPi / 180.0);
        double gravity_ff = kg * std::cos(angle_rad);

        return (kp * error) + (ki * integral_) + (kd * derivative) + gravity_ff;
    }

private:
    // Trailing underscores are a common C++ convention for private member vars.
    double integral_ = 0.0;
    double prev_error_ = 0.0;
    bool first_run_ = true;
};

// -----------------------------------------------------------------------------
// 3. Thread-Safe Shared State Between GUI Thread and UDP Control Thread
//
// Reading and writing normal variables from two threads at once is a "data race"
// (undefined behavior in C++). We prevent that in two ways:
//   - std::atomic<T>: For single numbers/booleans. Reads/writes happen in one
//     indivisible CPU step without needing a lock.
//   - std::mutex: For complex data (std::vector, std::string). Only one thread
//     can hold the lock at a time.
// -----------------------------------------------------------------------------
struct SharedState {
    // Live-tunable parameters. Brace-init `{...}` sets their starting values.
    std::atomic<float> kp{0.0f};
    std::atomic<float> ki{0.0f};
    std::atomic<float> kd{0.0f};
    std::atomic<float> kg{4.5f};       // Exact plant balance: 1.8 Nm / 0.4 Nm/V = 4.5 V
    std::atomic<float> target_deg{60.0f};
    std::atomic<bool> reset_integral{false};

    // Connection / thread lifecycle flags
    std::atomic<bool> running{false};
    std::atomic<bool> stop_requested{false};

    // Telemetry buffer & status string protected by data_mutex
    std::mutex data_mutex;
    std::vector<Sample> history;
    std::string status = "Idle. Start ./arm_plant, then click Connect.";
};

// -----------------------------------------------------------------------------
// 4. Background 100 Hz UDP Control Loop
//
// Note the `&` in `SharedState& state`: this passes `state` by REFERENCE
// (no copy is made), so both this thread and main() share the exact same object.
// -----------------------------------------------------------------------------
void RunUdpLoop(SharedState& state) {
    state.running = true;
    state.stop_requested = false;

    // These curly braces `{ ... }` create a short scope.
    // std::lock_guard locks `data_mutex` when created and AUTOMATICALLY unlocks
    // it when execution leaves the `}` block (even if an error/return occurs).
    // This pattern is called RAII in C++.
    {
        std::lock_guard<std::mutex> lock(state.data_mutex);
        state.history.clear();
        state.history.reserve(1050); // Pre-allocate space for ~10s at 100 Hz
        state.status = "Connecting to 127.0.0.1:8080...";
    }

    // Create a UDP socket (AF_INET = IPv4, SOCK_DGRAM = UDP, 0 = default protocol).
    // In Linux, sockets are just integer "file descriptors". Negative = error.
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        std::lock_guard<std::mutex> lock(state.data_mutex);
        state.status = "Error: Failed to create UDP socket.";
        state.running = false;
        return;
    }

    // Set a 250ms receive timeout (`{0 seconds, 250000 microseconds}`).
    // Without this, recvfrom() would block forever and the thread couldn't exit
    // cleanly if the user clicked "Stop Simulation".
    timeval tv{0, 250000};
    setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    // Describe the destination address (127.0.0.1:8080).
    // Trailing `{}` zero-initializes every field in the struct.
    sockaddr_in plant_addr{};
    plant_addr.sin_family = AF_INET;
    plant_addr.sin_port = htons(8080); // htons = host-to-network byte order
    inet_pton(AF_INET, "127.0.0.1", &plant_addr.sin_addr); // String IP -> binary

    // Send an initial 0V handshake packet so arm_plant learns our return port.
    // reinterpret_cast tells C++ "treat the memory address of init_cmd's struct
    // as a generic sockaddr pointer" (required by the C-style POSIX socket API).
    CommandPacket init_cmd{0.0};
    sendto(sockfd, &init_cmd, sizeof(init_cmd), 0,
           reinterpret_cast<sockaddr*>(&plant_addr), sizeof(plant_addr));

    PIDController pid;
    TelemetryPacket telem{};
    double last_time = 0.0;
    bool received_any = false;

    while (!state.stop_requested) {
        // Wait up to 250ms for the next TelemetryPacket from arm_plant.
        // ssize_t is a signed integer size type (negative means timeout/error).
        ssize_t bytes = recvfrom(sockfd, &telem, sizeof(telem), 0, nullptr, nullptr);
        if (bytes <= 0) {
            // Keep retrying the handshake while waiting for ./arm_plant to start
            if (!received_any) {
                sendto(sockfd, &init_cmd, sizeof(init_cmd), 0,
                       reinterpret_cast<sockaddr*>(&plant_addr), sizeof(plant_addr));
            }
            continue;
        }

        if (!received_any) {
            received_any = true;
            std::lock_guard<std::mutex> lock(state.data_mutex);
            state.status = "Connected! Receiving live telemetry...";
        }

        // .exchange(false) atomically reads the current flag AND sets it back
        // to false in one step, preventing a missed reset.
        if (state.reset_integral.exchange(false)) {
            pid.reset();
        }

        double dt = telem.timestamp - last_time;
        if (dt <= 0.0) dt = 0.01; // Fallback to nominal 100 Hz step
        last_time = telem.timestamp;

        // .load() safely reads the current value of each std::atomic<float>.
        double target = state.target_deg.load();
        double voltage = pid.calculate(
            target, telem.measured_angle_deg, dt,
            state.kp.load(), state.ki.load(), state.kd.load(), state.kg.load());

        // Send voltage command back to plant
        CommandPacket cmd{voltage};
        sendto(sockfd, &cmd, sizeof(cmd), 0,
               reinterpret_cast<sockaddr*>(&plant_addr), sizeof(plant_addr));

        // Lock briefly just to append the new sample to the shared history vector.
        // static_cast<float>(...) safely converts double -> float explicitly.
        {
            std::lock_guard<std::mutex> lock(state.data_mutex);
            state.history.push_back(Sample{
                static_cast<float>(telem.timestamp),
                static_cast<float>(target),
                static_cast<float>(telem.measured_angle_deg),
                static_cast<float>(telem.true_angle_deg),
                static_cast<float>(std::clamp(voltage, -12.0, 12.0))
            });
        }

        // if (telem.timestamp >= 9.98) {
        //     std::lock_guard<std::mutex> lock(state.data_mutex);
        //     state.status = "Run complete (10.0s). Restart ./arm_plant to run again.";
        //     break;
        // }   
        //    commented out for unlimited trials within GUI
    }

    if (state.stop_requested) {
        std::lock_guard<std::mutex> lock(state.data_mutex);
        state.status = "Stopped by user.";
    }

    close(sockfd);          // Release the OS socket resource
    state.running = false;
}

// -----------------------------------------------------------------------------
// 5. Helper: Save Telemetry to flight_data.csv (matches plot.py format)
//
// `const std::vector<Sample>&` means "pass by read-only reference": avoids
// copying the entire array while guaranteeing this function won't modify it.
// -----------------------------------------------------------------------------
bool ExportCsv(const std::vector<Sample>& samples, const std::string& filename) {
    std::ofstream log(filename);
    if (!log.is_open()) return false;
    log << "time,target,measured,true_angle,voltage\n";
    // Range-based for loop: reads each Sample by read-only reference (`const auto&`)
    for (const auto& s : samples) {
        log << s.time << "," << s.target << "," << s.measured << ","
            << s.true_angle << "," << s.voltage << "\n";
    }
    return true; // ofstream automatically closes the file when leaving this function
}

// -----------------------------------------------------------------------------
// 6. Custom ImDrawList Widgets (2D Arm + Oscilloscope Plots)
//
// ImGui lets you draw arbitrary shapes (lines, circles, rectangles, text) onto
// the current window using `ImDrawList*`. Because screen Y increases downward,
// we invert sin(angle) when converting math angles to screen pixels.
// -----------------------------------------------------------------------------
void DrawArmVisualizer(float true_deg, float measured_deg, float target_deg) {
    // Get remaining width inside the current child panel
    ImVec2 avail = ImGui::GetContentRegionAvail();
    float height = 180.0f;
    // p0 = top-left screen pixel of our drawing box; p1 = bottom-right pixel
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 p1(p0.x + avail.x, p0.y + height);
    ImDrawList* dl = ImGui::GetWindowDrawList();

    // Background box (IM_COL32 takes Red, Green, Blue, Alpha from 0..255)
    dl->AddRectFilled(p0, p1, IM_COL32(24, 26, 32, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(70, 75, 85, 255), 4.0f);

    // Pivot placed near lower-center so -45 deg to +135 deg fits comfortably
    ImVec2 pivot(p0.x + avail.x * 0.5f, p0.y + height * 0.68f);
    float arm_len = std::min(avail.x * 0.32f, height * 0.55f);

    // C++ lambda (anonymous inline helper function).
    // `[&]` captures local variables (`pivot`, etc.) by reference so we can use
    // them directly inside without passing them as extra arguments.
    auto angleToPt = [&](float deg, float len) -> ImVec2 {
        float rad = deg * static_cast<float>(kPi / 180.0);
        // 0 deg = horizontal right, +90 deg = straight up (subtract Y to go up)
        return ImVec2(pivot.x + std::cos(rad) * len, pivot.y - std::sin(rad) * len);
    };

    // Draw mechanical hard stops (-45 deg and +135 deg) and 0 deg reference
    dl->AddLine(pivot, angleToPt(-45.0f, arm_len * 1.1f), IM_COL32(120, 60, 60, 180), 1.5f);
    dl->AddLine(pivot, angleToPt(135.0f, arm_len * 1.1f), IM_COL32(120, 60, 60, 180), 1.5f);
    dl->AddLine(pivot, angleToPt(0.0f, arm_len * 1.05f), IM_COL32(80, 85, 95, 120), 1.0f);

    // Target angle ray (red)
    dl->AddLine(pivot, angleToPt(target_deg, arm_len * 1.05f), IM_COL32(230, 80, 80, 220), 2.0f);

    // Noisy encoder indicator (gray dot)
    dl->AddCircleFilled(angleToPt(measured_deg, arm_len), 5.0f, IM_COL32(180, 180, 180, 180));

    // True physical arm link (blue line + tip circle + center pivot circle)
    ImVec2 tip = angleToPt(true_deg, arm_len);
    dl->AddLine(pivot, tip, IM_COL32(70, 160, 255, 255), 6.0f);
    dl->AddCircleFilled(tip, 7.0f, IM_COL32(100, 190, 255, 255));
    dl->AddCircleFilled(pivot, 6.0f, IM_COL32(220, 220, 220, 255));

    // Format legend text safely into a fixed char buffer and draw it
    char buf[128];
    std::snprintf(buf, sizeof(buf), "True: %.1f deg | Encoder: %.1f deg | Target: %.1f deg",
                  true_deg, measured_deg, target_deg);
    dl->AddText(ImVec2(p0.x + 10, p0.y + 8), IM_COL32(220, 225, 235, 255), buf);

    // Reserve this rectangle's space in ImGui's layout cursor so the next widget
    // doesn't draw on top of it.
    ImGui::Dummy(ImVec2(avail.x, height));
}

void DrawAnglePlot(const std::vector<Sample>& samples, float height) {
    ImVec2 avail = ImGui::GetContentRegionAvail();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 p1(p0.x + avail.x, p0.y + height);
    ImDrawList* dl = ImGui::GetWindowDrawList();

    const float t_min = 0.0f, t_max = 10.0f;
    const float y_min = -50.0f, y_max = 140.0f;

    // Maps (time, degrees) into normalized [0..1] coordinates, then pixel coords.
    auto toScreen = [&](float t, float y) -> ImVec2 {
        float nx = std::clamp((t - t_min) / (t_max - t_min), 0.0f, 1.0f);
        float ny = std::clamp((y - y_min) / (y_max - y_min), 0.0f, 1.0f);
        return ImVec2(p0.x + nx * avail.x, p1.y - ny * height);
    };

    // Background & horizontal grid lines for key angles
    dl->AddRectFilled(p0, p1, IM_COL32(20, 22, 28, 255), 4.0f);
    for (float deg : {-45.0f, 0.0f, 45.0f, 60.0f, 90.0f, 135.0f}) {
        float y = toScreen(0.0f, deg).y;
        dl->AddLine(ImVec2(p0.x, y), ImVec2(p1.x, y), IM_COL32(55, 60, 70, 140), 1.0f);
        char lbl[16];
        std::snprintf(lbl, sizeof(lbl), "%.0f°", deg);
        dl->AddText(ImVec2(p0.x + 4, y - 14), IM_COL32(150, 155, 165, 200), lbl);
    }

    // External bump vertical marker at t = 4.0s
    float bump_x = toScreen(4.0f, 0.0f).x;
    dl->AddLine(ImVec2(bump_x, p0.y), ImVec2(bump_x, p1.y), IM_COL32(255, 165, 0, 200), 1.5f);
    dl->AddText(ImVec2(bump_x + 4, p0.y + 6), IM_COL32(255, 180, 60, 230), "Bump (4s)");

    // Connect each consecutive pair of samples with a line segment.
    // Starting at i = 1 lets us draw from samples[i-1] to samples[i].
    for (size_t i = 1; i < samples.size(); ++i) {
        const auto& a = samples[i - 1];
        const auto& b = samples[i];
        dl->AddLine(toScreen(a.time, a.measured),   toScreen(b.time, b.measured),   IM_COL32(140, 140, 140, 140), 1.0f);
        dl->AddLine(toScreen(a.time, a.target),     toScreen(b.time, b.target),     IM_COL32(235, 75, 75, 220),   1.5f);
        dl->AddLine(toScreen(a.time, a.true_angle), toScreen(b.time, b.true_angle), IM_COL32(70, 160, 255, 255),  2.2f);
    }

    dl->AddRect(p0, p1, IM_COL32(70, 75, 85, 255), 4.0f);
    ImGui::Dummy(ImVec2(avail.x, height));
}

void DrawVoltagePlot(const std::vector<Sample>& samples, float height) {
    ImVec2 avail = ImGui::GetContentRegionAvail();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 p1(p0.x + avail.x, p0.y + height);
    ImDrawList* dl = ImGui::GetWindowDrawList();

    auto toScreen = [&](float t, float v) -> ImVec2 {
        float nx = std::clamp(t / 10.0f, 0.0f, 1.0f);
        float ny = std::clamp((v + 13.0f) / 26.0f, 0.0f, 1.0f); // -13V to +13V padding
        return ImVec2(p0.x + nx * avail.x, p1.y - ny * height);
    };

    dl->AddRectFilled(p0, p1, IM_COL32(20, 22, 28, 255), 4.0f);
    for (float v : {-12.0f, 0.0f, 12.0f}) {
        float y = toScreen(0.0f, v).y;
        ImU32 col = (v == 0.0f) ? IM_COL32(70, 75, 85, 180) : IM_COL32(180, 70, 70, 140);
        dl->AddLine(ImVec2(p0.x, y), ImVec2(p1.x, y), col, 1.0f);
        char lbl[16];
        std::snprintf(lbl, sizeof(lbl), "%+.0fV", v);
        dl->AddText(ImVec2(p0.x + 4, y - 13), IM_COL32(160, 165, 175, 200), lbl);
    }

    for (size_t i = 1; i < samples.size(); ++i) {
        dl->AddLine(toScreen(samples[i - 1].time, samples[i - 1].voltage),
                    toScreen(samples[i].time, samples[i].voltage),
                    IM_COL32(90, 220, 140, 255), 2.0f);
    }

    dl->AddRect(p0, p1, IM_COL32(70, 75, 85, 255), 4.0f);
    ImGui::Dummy(ImVec2(avail.x, height));
}

// -----------------------------------------------------------------------------
// 7. Main Application Entry Point (SDL3 + SDL_Renderer + Dear ImGui)
// -----------------------------------------------------------------------------
int main(int, char**) {
    // Initialize SDL's video subsystem so we can create OS windows.
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::printf("Error: SDL_Init(): %s\n", SDL_GetError());
        return 1;
    }

    // Query display DPI scale (e.g., 1.0 on 1080p, 1.5/2.0 on HiDPI screens).
    float scale = SDL_GetDisplayContentScale(SDL_GetPrimaryDisplay());
    if (scale <= 0.0f) scale = 1.0f;

    SDL_WindowFlags flags = SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    SDL_Window* window = SDL_CreateWindow(
        "PID + Gravity FF Robot Arm Tuner",
        static_cast<int>(1150 * scale), static_cast<int>(720 * scale), flags);
    if (!window) {
        std::printf("Error: SDL_CreateWindow(): %s\n", SDL_GetError());
        return 1;
    }

    // Create SDL3's 2D renderer (`nullptr` picks the best available driver).
    // Works reliably with software rendering over xrdp without OpenGL issues.
    SDL_Renderer* renderer = SDL_CreateRenderer(window, nullptr);
    if (!renderer) {
        std::printf("Error: SDL_CreateRenderer(): %s\n", SDL_GetError());
        return 1;
    }
    SDL_SetRenderVSync(renderer, 1);

    // Initialize Dear ImGui context and link it to SDL3 + SDL_Renderer.
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.FrameRounding = 4.0f;
    style.GrabRounding = 4.0f;
    style.ScaleAllSizes(scale);
    style.FontScaleDpi = scale;

    ImGui_ImplSDL3_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer3_Init(renderer);

    SharedState state;
    std::thread udp_thread; // Empty thread handle until "Connect" is clicked
    int target_fps = 30;    // Default 30 FPS keeps xrdp responsive and low-CPU
    std::string export_msg;

    bool done = false;
    while (!done) {
        // Record timestamp at start of frame (milliseconds) for FPS capping.
        Uint64 frame_start = SDL_GetTicks();

        // Drain all pending OS/window/input events for this frame.
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            ImGui_ImplSDL3_ProcessEvent(&event); // Let ImGui see mouse/keyboard
            if (event.type == SDL_EVENT_QUIT ||
                (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED &&
                 event.window.windowID == SDL_GetWindowID(window))) {
                done = true;
            }
        }

        // Don't burn CPU redrawing while the window is minimized.
        if (SDL_GetWindowFlags(window) & SDL_WINDOW_MINIMIZED) {
            SDL_Delay(20);
            continue;
        }

        // Snapshot shared telemetry ONCE per frame into local copies so the
        // mutex is held only for a few microseconds instead of during drawing.
        std::vector<Sample> samples;
        std::string status_text;
        {
            std::lock_guard<std::mutex> lock(state.data_mutex);
            samples = state.history;
            status_text = state.status;
        }

        float cur_true = samples.empty() ? 0.0f : samples.back().true_angle;
        float cur_meas = samples.empty() ? 0.0f : samples.back().measured;
        float cur_volt = samples.empty() ? 0.0f : samples.back().voltage;
        float cur_time = samples.empty() ? 0.0f : samples.back().time;

        // Begin a new Dear ImGui frame
        ImGui_ImplSDLRenderer3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();

        // Make one full-window ImGui container that fills the entire SDL window
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin("PID Arm Dashboard", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

        // Left Control Panel (fixed width 320px * DPI scale, full height)
        ImGui::BeginChild("LeftPanel", ImVec2(320 * scale, 0), true);
        {
            ImGui::SeparatorText("UDP Connection");
            bool is_running = state.running.load();
            if (!is_running) {
                // ImVec2(-1, 32) means "stretch to full width, 32px tall"
                if (ImGui::Button("Connect & Run (UDP :8080)", ImVec2(-1, 32))) {
                    // If a previous run finished, .join() cleans up its thread
                    // handle before assigning a new thread (required in C++).
                    if (udp_thread.joinable()) udp_thread.join();
                    export_msg.clear();
                    // std::ref(state) passes `state` by reference into the thread
                    // because std::thread copies its arguments by default.
                    udp_thread = std::thread(RunUdpLoop, std::ref(state));
                }
            } else {
                if (ImGui::Button("Stop Simulation", ImVec2(-1, 32))) {
                    state.stop_requested = true;
                }
            }
            ImGui::TextWrapped("Status: %s", status_text.c_str());

            ImGui::SeparatorText("PID + Gravity FF Gains");
            float kp = state.kp.load();
            float ki = state.ki.load();
            float kd = state.kd.load();
            float kg = state.kg.load();
            float target = state.target_deg.load();

            // ImGui::SliderFloat takes a pointer (&kp) so it can edit the local
            // float directly, and returns true only on frames the user drags it.
            if (ImGui::SliderFloat("Kp (Prop)",    &kp, 0.0f, 1.5f, "%.3f")) state.kp = kp;
            if (ImGui::SliderFloat("Ki (Integ)",   &ki, 0.0f, 0.5f, "%.3f")) state.ki = ki;
            if (ImGui::SliderFloat("Kd (Deriv)",   &kd, 0.0f, 0.3f, "%.4f")) state.kd = kd;
            if (ImGui::SliderFloat("kG (Grav FF)", &kg, 0.0f, 8.0f, "%.2f V")) state.kg = kg;
            if (ImGui::SliderFloat("Target (deg)", &target, -45.0f, 135.0f, "%.1f°")) state.target_deg = target;

            ImGui::Spacing();
            if (ImGui::Button("Preset: FF-Only (PID=0)", ImVec2(-1, 0))) {
                state.kp = 0.0f; state.ki = 0.0f; state.kd = 0.0f; state.kg = 4.5f;
                state.reset_integral = true;
            }
            if (ImGui::Button("Preset: PD + G Starter", ImVec2(-1, 0))) {
                state.kp = 0.25f; state.ki = 0.0f; state.kd = 0.04f; state.kg = 4.5f;
                state.reset_integral = true;
            }
            if (ImGui::Button("Reset Integral Term", ImVec2(-1, 0))) {
                state.reset_integral = true;
            }

            ImGui::SeparatorText("Live Telemetry");
            ImGui::Text("Sim Time:    %.2f / 10.00 s", cur_time);
            ImGui::Text("True Angle:  %+.2f deg", cur_true);
            ImGui::Text("Error:       %+.2f deg", target - cur_true);
            ImGui::Text("Voltage:     %+.2f V  %s", cur_volt,
                        (std::abs(cur_volt) >= 11.99f) ? "[SATURATED]" : "");

            ImGui::SeparatorText("Data & Performance");
            if (ImGui::Button("Export flight_data.csv", ImVec2(-1, 0))) {
                export_msg = ExportCsv(samples, "flight_data.csv")
                    ? "Saved flight_data.csv!" : "Failed to save CSV.";
            }
            if (!export_msg.empty()) ImGui::Text("%s", export_msg.c_str());

            ImGui::SliderInt("GUI FPS Cap", &target_fps, 15, 60);
            ImGui::Text("Actual: %.1f FPS (xrdp friendly)", io.Framerate);
        }
        ImGui::EndChild();

        // Place RightPanel next to LeftPanel horizontally instead of below it.
        ImGui::SameLine();

        // Right Panel: 2D Arm + Angle Graph + Voltage Graph (fills remaining space)
        ImGui::BeginChild("RightPanel", ImVec2(0, 0), false);
        {
            ImGui::SeparatorText("2D Robot Arm Visualizer (-45° to +135° stops)");
            DrawArmVisualizer(cur_true, cur_meas, state.target_deg.load());

            ImGui::SeparatorText("Angle vs. Time (Blue: True | Red: Target | Gray: Encoder)");
            float remaining = ImGui::GetContentRegionAvail().y;
            float angle_h = std::max(140.0f, remaining * 0.62f - 24.0f);
            DrawAnglePlot(samples, angle_h);

            ImGui::SeparatorText("Motor Command Voltage (-12V to +12V)");
            float volt_h = std::max(80.0f, ImGui::GetContentRegionAvail().y - 4.0f);
            DrawVoltagePlot(samples, volt_h);
        }
        ImGui::EndChild();

        ImGui::End();

        // Finalize ImGui draw commands, clear the SDL canvas, and present frame.
        ImGui::Render();
        SDL_SetRenderScale(renderer, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
        SDL_SetRenderDrawColor(renderer, 18, 20, 24, 255);
        SDL_RenderClear(renderer);
        ImGui_ImplSDLRenderer3_RenderDrawData(ImGui::GetDrawData(), renderer);
        SDL_RenderPresent(renderer);

        // Software frame-rate cap so xrdp stays smooth instead of flooding at 450+ FPS.
        Uint64 elapsed = SDL_GetTicks() - frame_start;
        Uint64 frame_budget = static_cast<Uint64>(1000 / std::max(1, target_fps));
        if (elapsed < frame_budget) {
            SDL_Delay(static_cast<Uint32>(frame_budget - elapsed));
        }
    }

    // Signal the background thread to stop and WAIT for it to finish cleanly
    // before exiting main() (destroying a still-running std::thread crashes).
    state.stop_requested = true;
    if (udp_thread.joinable()) udp_thread.join();

    // Tear down Dear ImGui and SDL3 in reverse initialization order.
    ImGui_ImplSDLRenderer3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}