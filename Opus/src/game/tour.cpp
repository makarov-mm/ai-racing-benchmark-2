#include "game/tour.hpp"

#include <format>
#include <sstream>

#include "core/log.hpp"

namespace kromka {
namespace {

// Commands: restart | run SECONDS | until RACE_CLOCK | place DRIVER S LATERAL KMH | recover DRIVER | action NAME | hud on/off | f3 on/off |
// chase NAME | hood NAME | orbit NAME DRIVER DISTANCE YAW PITCH FOV | look NAME S LATERAL HEIGHT YAW PITCH FOV |
// film NAME FRAMES chase/hood (consecutive frames at 60 frames per second, drawn exactly as in the game, to look for flicker and ghosts)
constexpr std::string_view kTrialScript = R"(
place PLAYER -14 0 0
orbit start PLAYER 5.4 32 9 52
orbit front PLAYER 5.0 148 7 48
place PLAYER 40 0 0
orbit wheel PLAYER 2.6 62 6 48
place PLAYER 610 0 0
orbit sea PLAYER 6.0 -30 10 56
place PLAYER 1196 1 0
orbit gallery PLAYER 5.8 28 8 56
place PLAYER 1486 -1 0
orbit hairpin PLAYER 6.4 40 14 58
place PLAYER 1735 0 0
orbit forest PLAYER 6.0 -26 9 56
place PLAYER 2470 0 0
orbit pass PLAYER 6.2 30 11 56
run 4
place PLAYER -14 0 0
action launch
orbit launch PLAYER 5.6 40 9 54
place PLAYER 1440 -1 92
action handbrake
orbit slide PLAYER 8.5 55 16 56
place PLAYER 170 4.6 120
action wall
orbit sparks PLAYER 5.6 62 12 54
place PLAYER 1490 -8.5 80
action gravel
orbit gravel PLAYER 7.0 60 12 56
place PLAYER 790 -2.4 105
action coast
orbit spray PLAYER 6.5 35 9 56
)";

// The race with seed 42 as it really unfolds; the test driver of the benchmark sits in the car of the player. Only the last part places cars by hand.
constexpr std::string_view kRaceScript = R"(
hud on
run 1.6
chase grid
hud off
look grid_front 8 0 1.7 180 -6 44
hud on
until 0.9
chase launch
until 8.1
hud off
orbit spray_side GREEN 8 30 8 48
hud on
until 14.2
hood hood
until 18.6
chase overtake
hud off
orbit overtake_side BLUE 9 -58 10 52
hud on
until 25.35
chase corner_puddle
until 39.7
chase gallery
until 41.2
chase gallery_exit
until 44.4
chase braking_puddle
hud off
until 50.7
orbit spray_hairpin GREEN 7.5 -35 9 54
hud on
until 81.55
chase spray
f3 on
chase diagnostics
f3 off
hud off
until 82.6
look wet_tracks 2514 -1.6 1.5 0 -13 52
hud on
until 113.2
chase player_passes
until 184.2
chase finish_table
until 190.5
chase final_table

# Recoveries right after the start: the penalties change the order in which the cars cross the line.
restart
until 0.5
recover PLAYER
until 1
recover PLAYER
until 1.5
recover BLUE
until 195
chase penalty_table

# A yellow car that the camera does not see is visible in the pool. Both modes, same tick.
restart
run 9
place YELLOW 829 -3.0 0
place BLUE 840 1.6 0
place PLAYER 700 0 0
hud off
look hidden_car 821 -3.0 1.0 0 -34 42
look hidden_car_context 821 -3.0 1.0 0 -12 60
place PLAYER 1215 0 0
hood gallery_hood
place GREEN 1206 -1.4 0
orbit gallery_paint GREEN 6.5 32 8 50
)";

std::vector<std::vector<std::string>> parse(std::istream& in) {
    std::vector<std::vector<std::string>> out;
    for (std::string line; std::getline(in, line);) {
        std::istringstream words(line.substr(0, line.find('#')));
        std::vector<std::string> row;
        for (std::string w; words >> w;) row.push_back(w);
        if (!row.empty()) out.push_back(std::move(row));
    }
    return out;
}

}  // namespace

Tour::Tour(std::filesystem::path directory, bool race, int settleFrames, double leadIn) : directory_(std::move(directory)), leadIn_(leadIn), settleFrames_(settleFrames) {
    std::error_code ignored;
    std::filesystem::create_directories(directory_, ignored);
    if (std::ifstream file(directory_ / "script.txt"); file) script_ = parse(file);
    if (script_.empty()) {
        std::istringstream text{std::string(race ? kRaceScript : kTrialScript)};
        script_ = parse(text);
    }
    states_.open(directory_ / "states.txt");
}

void Tour::advance(GameSession& session, double seconds, const Controls& controls) {
    // Two ticks per presented frame, as at 60 frames per second: camera and particles move as in the game.
    session.overrideCamera(std::nullopt);
    const auto ticks = std::int64_t(std::llround(seconds / kPhysicsStep));
    for (std::int64_t i = 0; i < ticks; ++i) {
        session.tick({controls, false});
        if (i % 2 == 1) session.present(float(2 * kPhysicsStep), 1);
    }
    if (ticks % 2 == 1) session.present(float(kPhysicsStep), 1);
}

void Tour::travel(GameSession& session, double seconds) {
    const auto ticks = std::int64_t(std::llround(seconds / kPhysicsStep));
    lead_ = int(std::min(ticks / 2, std::int64_t(std::llround(leadIn_ * 60))));
    advance(session, double(ticks - 2 * lead_) * kPhysicsStep);
    session.cut();
}

void Tour::perform(GameSession& session, std::string_view action) {
    if (action == "launch") {
        advance(session, 1.3, {.throttle = 1});
    } else if (action == "handbrake") {
        advance(session, 0.25, {.throttle = 0.3, .steer = 1});
        advance(session, 0.75, {.throttle = 0.2, .steer = 1, .handbrake = true});
        advance(session, 0.55, {.throttle = 1, .steer = -0.4});
    } else if (action == "wall") {
        advance(session, 1.24, {.throttle = 0.6, .steer = 1});
    } else if (action == "gravel") {
        advance(session, 0.7, {.throttle = 0.4, .steer = 1, .handbrake = true});
    } else if (action == "coast") {
        advance(session, 0.95, {.throttle = 0.4});
    } else if (action == "brake") {
        advance(session, 0.8, {.brake = 1});
    } else {
        log::warning("Capture script: unknown action {}", action);
    }
}

bool Tour::execute(const Words& words, GameSession& session) {
    Simulation& sim = session.simulation();
    const std::string& verb = words[0];
    const auto number = [&](std::size_t i, double fallback = 0) { return i < words.size() ? std::atof(words[i].c_str()) : fallback; };
    const auto driver = [&](std::size_t i) -> std::size_t {
        for (std::size_t k = 0; k < sim.racers().size(); ++k)
            if (i < words.size() && words[i] == kCars[k].driver) return k;
        return Simulation::kPlayer;
    };
    const auto camera = [&](bool hood) {
        session.overrideCamera(std::nullopt);
        if (session.camera().hood() != hood) session.camera().toggle(), session.camera().snap(), session.cut();
        session.present(0, 1);
    };
    const auto axes = [&](const DVec3& tangent, float yaw, float pitch) {
        const Vec3 forward = normalize(Vec3{float(tangent.x), 0, float(tangent.z)}), right = normalize(cross(forward, Vec3{0, 1, 0}));
        return (forward * std::cos(yaw) + right * std::sin(yaw)) * std::cos(pitch) + Vec3{0, std::sin(pitch), 0};
    };
    if (verb == "restart") session.restart();
    else if (verb == "run") travel(session, number(1));
    else if (verb == "until") {
        while (sim.race().holdOnGrid()) advance(session, 2 * kPhysicsStep);
        travel(session, std::max(number(1) - sim.race().sinceStart(), 0.0));
    } else if (verb == "place") {
        session.place(driver(1), wrap(number(2), sim.track().length()), number(3), number(4) / 3.6);
        session.present(0, 1);
    } else if (verb == "recover") {
        sim.resetToTrack(driver(1));  // the same as the key R
    } else if (verb == "action") {
        while (sim.race().holdOnGrid()) sim.tick({});  // the grid releases the car first
        perform(session, words.size() > 1 ? words[1] : "");
    } else if (verb == "hud") hud_ = words.size() > 1 && words[1] == "on";
    else if (verb == "f3") diagnostics_ = words.size() > 1 && words[1] == "on";
    else if (verb == "chase" || verb == "hood") camera(verb == "hood");
    else if (verb == "film") {
        camera(words.back() == "hood");
        film_ = int(number(2, 60));
        frame_ = 0;
    }
    else if (verb == "orbit" || verb == "look") {
        gfx::Camera c;
        const std::size_t base = verb == "orbit" ? 3 : 5;
        const float yaw = radians(float(number(base + (verb == "orbit" ? 1 : 0)))), pitch = radians(float(number(base + (verb == "orbit" ? 2 : 1))));
        c.fovY = radians(float(number(base + (verb == "orbit" ? 3 : 2), 56)));
        if (verb == "orbit") {
            // The camera looks at the car from the given side: yaw 0 is right behind it.
            const VehiclePose& pose = session.pose(driver(2));
            const Vec3 back = -axes(rotate(pose.orientation, DVec3{0, 0, -1}), -yaw, -pitch);
            const Vec3 target = toFloat(pose.position) + Vec3{0, 0.18f, 0};
            c.position = target + back * float(number(3, 6));
            c.forward = -back;
        } else {
            const double s = wrap(number(2), sim.track().length());
            c.position = toFloat(sim.track().surfacePoint(s, number(3))) + Vec3{0, float(number(4, 1.7)), 0};
            c.forward = normalize(axes(sim.track().frame(s).tangent, yaw, pitch));
        }
        session.overrideCamera(c);
        session.cut();
        session.present(0, 1);
    } else {
        log::warning("Capture script: unknown command {}", verb);
    }
    if (verb != "chase" && verb != "hood" && verb != "orbit" && verb != "look" && verb != "film") return false;
    name_ = words.size() > 1 ? words[1] : std::format("view_{}", line_);
    return true;
}

void Tour::describeState(const GameSession& session, const gfx::Renderer& renderer) {
    const Simulation& sim = session.simulation();
    states_ << std::format("{}: tick {}, race clock {:.3f} s, seed {}, state {:016x}, reflections {}\n", name_, sim.tickCount(), sim.race().sinceStart(), sim.setup().seed, sim.stateHash(),
                           renderer.rayTraced() ? "ray traced" : "raster");
    for (std::size_t i = 0; i < sim.racers().size(); ++i) {
        const Racer& r = sim.racers()[i];
        states_ << std::format("    {:6}  s {:8.2f} m  lateral {:+6.2f} m  {:6.1f} km/h\n", kCars[i].driver, r.coord.s, r.coord.lateral, r.vehicle.forwardSpeed() * 3.6);
    }
    states_.flush();
}

bool Tour::next(GameSession& session, gfx::Renderer& renderer) {
    const auto movingFrame = [&](int& left) {
        --left;
        advance(session, 2 * kPhysicsStep);
        return true;
    };
    if (film_ > 0) {
        renderer.requestScreenshot(directory_ / std::format("{}_{:03}.bmp", name_, frame_++));
        return movingFrame(film_);
    }
    if (settle_ > 0) {
        session.present(0, 1);
        if (--settle_ == 0) {
            renderer.requestScreenshot(directory_ / std::format("{}.bmp", name_));
            describeState(session, renderer);
        }
        return true;
    }
    while (lead_ == 0 && line_ < script_.size())
        if (execute(script_[line_++], session)) {
            settle_ = film_ > 0 ? 0 : settleFrames_ - 1;
            return true;
        }
    return lead_ > 0 && movingFrame(lead_);
}

}  // namespace kromka
