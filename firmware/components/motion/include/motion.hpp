#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace mr6 {
constexpr std::size_t AxisCount = 6;
using Axes = std::array<double, AxisCount>;
using Pose = std::array<double, AxisCount>; // x/y/z mm, roll/pitch/yaw deg; Rz(yaw)*Ry(pitch)*Rx(roll)
struct Axis {
    double a = 0, alpha = 0, d = 0, offset = 0; // standard DH; mm and degrees
    double min = -60, max = 60, deg_s = 45, direction = 1;
};
using Config = std::array<Axis, AxisCount>;
using Points = std::map<int, Axes>;
enum class Profile { Trapezoid, SCurve };
using PreflightGuard = bool(*)(void*);  // true: continue; must not block, throw, or acquire the controller lock

Config default_config() noexcept;
bool valid_config(const Config& cfg) noexcept;
bool within_limits(const Config& cfg, const Axes& q) noexcept;
Pose fk(const Config& cfg, const Axes& q) noexcept;
Pose offset_pose(const Pose& pose, int axis, double delta, bool tool) noexcept;
bool ik(const Config& cfg, const Pose& target, const Axes& seed, Axes& solution, std::string& error);
const char* profile_name(Profile profile) noexcept;

class Controller {
public:
    enum class State { Idle, Running, Paused, Fault };
    bool configure(const Config& cfg, std::string& error);
    bool reset_position(const Axes& q, std::string& error);
    bool load(std::string_view program, const Points& points, std::string& error);
    bool start(bool step, std::string& error);
    bool pause() noexcept;
    bool resume() noexcept;
    void stop() noexcept;
    bool jog_joint(const Axes& absolute, double percent, std::string& error);
    bool jog_pose(const Pose& absolute, double mm_s, std::string& error);
    void tick(double dt_seconds, uint32_t di);
    const Axes& axes() const noexcept { return q_; }
    const Config& config() const noexcept { return cfg_; }
    Pose pose() const noexcept { return fk(cfg_, q_); }
    uint32_t outputs() const noexcept { return outputs_; }
    std::string_view error() const noexcept { return error_; }
    State state() const noexcept { return state_; }
    std::size_t line() const noexcept;
    double override_percent() const noexcept { return override_ * 100.; }
    void set_override(double percent) noexcept;
    void set_preflight_guard(PreflightGuard check,void* ctx=nullptr) noexcept { check_=check; check_ctx_=ctx; }
    void set_profile(Profile profile) noexcept { profile_ = profile; }

private:
    enum class Op { J, L, Wait, Out, WaitIn, Jump, Label, End };
    struct Instruction {
        Op op = Op::End;
        int arg = 0;
        std::size_t line = 0;
        double value = 0;
        bool level = false;
    };
    struct Plan {
        static constexpr std::size_t MaxIntervals = 192;
        // Allocate only as large as the new checked path, never in the step loop.
        std::vector<Axes> q;
        double seconds = 0, time = 0;
        Profile profile = Profile::Trapezoid;
    };
    bool joint_plan(const Axes&, double, std::string&);
    bool linear_plan(const Pose&, double, std::string&);
    void finish_instruction(std::size_t next) noexcept;
    void fault(std::string_view why);
    Config cfg_ = default_config();
    Axes q_{};
    Points points_;
    std::vector<Instruction> program_;
    std::map<int,std::size_t> labels_;
    State state_ = State::Idle;
    Profile profile_ = Profile::Trapezoid;
    PreflightGuard check_ = nullptr;
    void* check_ctx_ = nullptr;
    std::size_t pc_ = 0, executed_ = 0;
    uint32_t outputs_ = 0;
    double override_ = 1, applied_override_ = 1, wait_remaining_ = -1, wait_input_elapsed_ = 0;
    bool step_ = false, in_program_ = false;
    Plan plan_;
    std::string error_;
};
} // namespace mr6
