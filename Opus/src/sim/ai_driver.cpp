#include "sim/ai_driver.hpp"

#include <algorithm>

#include "core/random.hpp"

namespace kromka {
namespace {

constexpr double kFollowBraking = 6.0;    // m/s^2 used to keep the distance to a car ahead
constexpr double kEdgeRoom = 0.20;        // m between the body and the edge of the asphalt
constexpr double kSharedEdge = 0.45;      // m left beyond a car alongside
constexpr double kCooldownSpeed = 24.0;   // m/s after the finish
constexpr double kStuckSpeed = 1.2;       // m/s
constexpr double kObstacleSpeed = 9.0;    // m/s, slower cars are driven around as soon as there is room
constexpr double kVerge = 0.9;            // m beyond the edge that may be used around an obstacle
constexpr double kOffLine = 0.955;        // corner speed away from the practised line

// Distance in which the car can move sideways by the given amount at walking pace: two opposite arcs of the tightest radius.
double roomToTurn(double sideways) { return 0.75 * std::sqrt(4 * 4.2 * std::max(sideways, 0.0)); }

double hashed(std::uint32_t seed, std::uint32_t a, std::uint32_t b) {
    Rng rng(seed * 2654435761u + a * 40503u + b * 9973u + 17u);
    return double(rng.unit());
}

}  // namespace

AiDriver::AiDriver(const Track& track, const RoadSurvey& survey, const DriverProfile& profile, const VehicleConfig& car, std::uint32_t seed)
    : track_(&track), profile_(profile), plan_(survey, profile, car), seed_(seed) {
    restart(0, 0);
    launching_ = false;
    blend_ = blendGoal_ = 0;
}

void AiDriver::restart(double gridS, double gridLateral) {
    ticks_ = 0;
    history_ = {};
    sinceDecision_ = 1;
    mode_ = Mode::Line;
    target_ = kMaxCars;
    // The start lane is kept until the field has stretched.
    lane_ = laneGoal_ = gridLateral;
    blend_ = blendGoal_ = 1;
    launching_ = true;
    pace_.fill(1.0);
    side_ = doubt_ = blendSpeed_ = 0;
    low_ = -20, high_ = 20;
    launchEnd_ = gridS + 95;
    lastS_ = gridS;
    launchDelay_ = profile_.reaction * (0.8 + 0.5 * hashed(seed_, 1, 2));
    abandoned_ = 0;
    lateBraking_ = wideLine_ = mistakeFrom_ = mistakeTo_ = 0;
    lastCorner_ = -1;
    stuckTime_ = reverseTime_ = troubleTime_ = 0;
    attempts_ = 0;
}

void AiDriver::afterReset() {
    mode_ = Mode::Line;
    target_ = kMaxCars;
    blend_ = blendGoal_ = 0;
    launching_ = false;
    abandoned_ = 1;
    side_ = doubt_ = blendSpeed_ = 0;
    low_ = -20, high_ = 20;
    lateBraking_ = wideLine_ = 0;
    stuckTime_ = reverseTime_ = troubleTime_ = 0;
    attempts_ = 0;
}

void AiDriver::observe(std::span<const CarView> cars) {
    auto& now = history_[ticks_ % history_.size()];
    now = {};
    std::ranges::copy(cars.first(std::min(cars.size(), kMaxCars)), now.begin());
    ++ticks_;
}

std::size_t AiDriver::rivals(const Self& me, std::size_t self, std::span<const CarView> cars, std::array<Rival, kMaxCars>& out) const {
    std::size_t count = 0;
    for (std::size_t i = 0; i < cars.size() && i < kMaxCars; ++i) {
        const CarView& c = cars[i];
        if (i == self || !c.present) continue;
        double ahead = wrapDelta(c.s, me.s, plan_.survey().length());
        if (std::abs(ahead) > 160) continue;
        // On the inside of a tight bend the cars are closer than their distances along the axis.
        ahead *= std::clamp(1 - plan_.survey().at(me.s + 0.5 * ahead).curvature * 0.5 * (me.lateral + c.lateral), 0.6, 1.4);
        out[count++] = {i, ahead, c.lateral, c.along, c.across, c.halfLength, c.halfWidth};
    }
    std::ranges::sort(out.begin(), out.begin() + std::ptrdiff_t(count), {}, &Rival::ahead);
    return count;
}

// ---------------------------------------------------------------- line

// Slow wandering around the line: a smooth function of the distance, never noise per frame.
double AiDriver::wander(double s) const {
    const double noise = double(gradientNoise(float(s) / 64.0f, float(seed_ % 997) * 0.731f, seed_)) + 0.4 * double(gradientNoise(float(s) / 23.0f, 3.7f, seed_ + 5));
    double offset = 2.6 * profile_.lineVariation * noise;
    if (wideLine_ != 0) offset += wideLine_ * smoothstep(0.0, 25.0, s - mistakeFrom_) * (1 - smoothstep(0.0, 30.0, s - mistakeTo_));
    return offset;
}

double AiDriver::pathLateral(double s) const {
    const double line = plan_.offset(s) + wander(s);
    const double limit = plan_.survey().at(s).halfWidth + 0.2;
    // Limits next to other cars matter here and now; farther ahead the own path is free again.
    const double reach = 18 + 0.7 * hereV_, near = 1 - smoothstep(reach, reach + 30, s - hereS_);
    const double low = lerp(-limit, std::min(low_, high_), near), high = lerp(limit, std::max(low_, high_), near);
    // Where the move will be by the time the car gets there.
    const double blend = saturate(blend_ + blendSpeed_ * std::max(s - hereS_, 0.0) / std::max(hereV_, 5.0));
    return std::clamp(std::clamp(lerp(line, lane_, blend), low, high), -limit, limit);
}

// Curvature of the line or of the lane that replaces it. The move between them is slow enough to be left out.
double AiDriver::pathCurvature(double s) const {
    const double axis = plan_.survey().at(s).curvature, y = pathLateral(s);
    const auto parallel = [&](double lateral) { return axis / std::max(1 - axis * lateral, 0.3); };
    const double blend = saturate(blend_ + blendSpeed_ * std::max(s - hereS_, 0.0) / std::max(hereV_, 5.0));
    const bool limited = std::abs(y - lerp(plan_.offset(s) + wander(s), lane_, blend)) > 0.05;
    return limited ? parallel(y) : lerp(plan_.curvature(s), parallel(lane_), blend);
}

// Occasional errors: braking late and running wide in one corner, small enough to be recovered.
void AiDriver::updateMistakes(const Self& me, int lap) {
    if (profile_.mistakeChance <= 0) return;
    const double look = me.s + 60;
    if (std::abs(plan_.curvature(look)) < 0.0065) return;
    const int corner = int(wrap(look, plan_.survey().length()) / 120) + 100 * (lap + 1);
    if (corner == lastCorner_ || me.s < mistakeTo_ + 40) return;
    lastCorner_ = corner;
    lateBraking_ = wideLine_ = 0;
    if (hashed(seed_, std::uint32_t(corner), 77) >= profile_.mistakeChance) return;
    mistakeFrom_ = me.s + 35;
    mistakeTo_ = me.s + 95;
    wideLine_ = -std::copysign(profile_.mistakeSize, plan_.curvature(look));
    lateBraking_ = 10 * profile_.mistakeSize;
}

// ---------------------------------------------------------------- traffic

// Learns by watching how fast the others take the corners compared with the own plan.
void AiDriver::judgePace(const Self& me, std::span<const Rival> all) {
    for (const Rival& r : all) {
        if (r.ahead < -10 || r.ahead > 90) continue;
        const double s = me.s + r.ahead, planned = plan_.speed(s);
        if (std::abs(plan_.curvature(s)) < 0.0045 || planned > 46) continue;
        pace_[r.index] += (std::clamp(r.along / planned, 0.4, 1.15) - pace_[r.index]) * damp(0.9, kPhysicsStep);
    }
}

// Speed advantage in m/s that can be used for a pass within the next seconds.
double AiDriver::advantage(const Self& me, const Rival& target) const {
    const double closing = me.v - target.along;
    // On a straight all cars accelerate alike, so the difference shows in corners and braking zones.
    double corner = 1e9;
    for (double d = 0; d < 20 + 2.2 * me.v; d += 8) corner = std::min(corner, plan_.speed(me.s + target.ahead + d));
    const double cornering = corner < 46 ? corner * (1 - pace_[target.index]) : 0;
    return std::max(closing, cornering);
}

double AiDriver::scorePass(const Self& me, const Rival& target, std::span<const Rival> all, double side, double& lane) const {
    constexpr double impossible = -100;
    const RoadSurvey& survey = plan_.survey();
    const bool obstacle = target.along < kObstacleSpeed;
    const double needed = target.halfWidth + me.halfWidth + (obstacle ? std::min(profile_.sideClearance, 0.35) : profile_.sideClearance);
    const double gain = std::max(advantage(me, target), 1.5);
    const double distance = std::max(target.gap(me.halfLength), 0.0) + 2 * (me.halfLength + target.halfLength) + 3;
    const double runway = std::min(distance / gain * std::max(me.v, 8.0), 220.0);

    // The narrowest road along the pass and the first corner inside it.
    double half = survey.at(me.s).halfWidth, corner = 0, cornerAt = 1e9;
    for (double d = 0; d <= std::max(runway, 90.0); d += 6) {
        if (d < 60) half = std::min(half, survey.at(me.s + d).halfWidth);
        const double k = plan_.curvature(me.s + d);
        if (cornerAt > 1e8 && std::abs(k) > 0.0085) cornerAt = d, corner = k;
    }
    // The other car will move towards the line of the next corner while it is being passed.
    const double soon = std::clamp(target.gap(me.halfLength) / gain + 0.6, 0.6, 1.6) * std::max(target.along, 0.0), where = me.s + target.ahead;
    const double later = target.lateral + 0.8 * (plan_.offset(where + soon) - plan_.offset(where));
    const double rival = side > 0 ? std::max(target.lateral, later) : std::min(target.lateral, later);
    // Two wheels may use the verge to get around a car that blocks the road.
    const double limit = half - me.halfWidth - kEdgeRoom + (obstacle ? kVerge : 0.0);
    double y = rival + side * needed;
    if (side * y > limit) return impossible;  // no room between the car and the edge
    // Prefer the own line when it is already beyond the minimum clearance.
    const double line = plan_.offset(me.s + target.ahead + 8);
    if (side * line > side * y) y = std::clamp(line, -limit, limit);
    const bool alongside = target.ahead < me.halfLength + target.halfLength;
    // Farther out than necessary is fine next to the other car: no reason to close in.
    if (target.gap(me.halfLength) < 3 && side * me.lateral > side * y) y = std::clamp(me.lateral, -limit, limit);
    lane = y;

    double score = 1.4 + 0.35 * std::min(limit - side * y, 2.0) - 0.18 * std::abs(y - me.lateral);
    if (cornerAt < runway + 30) {
        // The inside of the next corner belongs to the car that gets there alongside.
        const bool inside = corner * side > 0;
        const double atTurnIn = target.ahead - gain * std::max(cornerAt - 8, 0.0) / std::max(me.v, 8.0);
        if (inside) score += atTurnIn > 0.55 * (me.halfLength + target.halfLength) ? -4.0 : 0.9;
        else score -= alongside ? 0.6 : 1.8;
    }
    // Water in the corridor and cars that already use it.
    double depth = 0;
    for (double d = 0; d < 50; d += 5) depth = std::max(depth, survey.water(std::size_t(wrap(me.s + d, survey.length()) / survey.step()), y));
    score -= (obstacle ? 0.08 : 0.45) * std::max(depth - 0.6 * profile_.puddleDepth, 0.0);
    // Standing behind a car that does not move is worse than any way around it.
    if (obstacle) score += 2.5;
    for (const Rival& r : all)
        if (r.index != target.index && r.ahead > -me.halfLength - r.halfLength - 2 && r.ahead < target.ahead + 30 && std::abs(r.lateral - y) < r.halfWidth + me.halfWidth + 0.3 && r.along < me.v + 3)
            score -= 2.4;
    return score;
}

void AiDriver::decide(const Self& me, std::span<const Rival> all, double sinceStart) {
    if (mode_ == Mode::Cooldown) return;
    if (launching_ && me.s < launchEnd_ && sinceStart < 9) {
        // On the way to the first corner everybody keeps the own column, unless the car ahead is slow.
        const auto blocked = std::ranges::find_if(all, [&](const Rival& r) {
            return r.ahead > 0 && r.gap(me.halfLength) < 6 && me.v > r.along + 3 && std::abs(r.lateral - me.lateral) < r.halfWidth + me.halfWidth;
        });
        if (blocked == all.end()) return;
    }
    launching_ = false;
    const auto release = [&](Mode mode, std::size_t target) {
        mode_ = mode;
        target_ = target;
        blendGoal_ = 0;
        side_ = doubt_ = 0;
    };

    // A pass in progress keeps its side; it ends when the other car is behind or when it has become impossible.
    if (mode_ == Mode::Pass) {
        const auto target = std::ranges::find_if(all, [&](const Rival& r) { return r.index == target_; });
        if (target == all.end() || target->ahead < -(me.halfLength + target->halfLength) - 1.0 - 0.04 * me.v || target->ahead > 70) {
            release(Mode::Line, kMaxCars);
        } else {
            double lane = laneGoal_;
            const double score = scorePass(me, *target, all, side_, lane);
            const bool alongside = std::abs(target->ahead) < me.halfLength + target->halfLength;
            const bool fading = !alongside && advantage(me, *target) < 0.3 * profile_.passMargin;
            if (score > -50) laneGoal_ = lane;
            doubt_ = score < 0.2 || fading ? doubt_ + profile_.latency : 0;
            if (target->along < kObstacleSpeed && score > -50) doubt_ = 0;
            if (!alongside && (doubt_ > 0.45 || (score < -1.5 && target->ahead > 0 && target->along > kObstacleSpeed))) {
                abandoned_ = 1.2;
                release(Mode::Follow, target_);
            }
            return;
        }
    }

    // The nearest car ahead decides what to do next.
    const auto nearest = std::ranges::find_if(all, [&](const Rival& r) {
        const bool slow = r.along < 0.55 * std::min(plan_.speed(me.s + r.ahead), me.v + 6);
        return r.ahead > 0 && r.gap(me.halfLength) < (slow ? 90.0 : 8.0 + 0.75 * me.v);
    });
    if (nearest == all.end()) {
        release(Mode::Line, kMaxCars);
        return;
    }
    const double gain = advantage(me, *nearest);
    const double gap = nearest->gap(me.halfLength);
    // Leaving the line costs time, so the move starts only when it can be completed.
    // An obstacle is different: the earlier the car moves over, the less speed it loses.
    const bool obstacle = nearest->along < kObstacleSpeed && gain > 0.5;
    if ((abandoned_ <= 0 && gain > profile_.passMargin && (gap < 5 + 0.06 * me.v || gap / gain < 1.6)) || (obstacle && gap < 95) || (nearest->along < 1 && gap < 20)) {
        double best = 0.5, chosen = 0, bestLane = 0;
        for (const double side : {-1.0, 1.0}) {
            double lane = 0;
            const double score = scorePass(me, *nearest, all, side, lane);
            if (score > best) best = score, chosen = side, bestLane = lane;
        }
        if (chosen != 0) {
            mode_ = Mode::Pass;
            target_ = nearest->index;
            side_ = chosen;
            laneGoal_ = bestLane;
            blendGoal_ = 1;
            doubt_ = 0;
            return;
        }
    }
    release(Mode::Follow, nearest->index);
}

// Moves the lane gradually and keeps room for cars alongside.
void AiDriver::updateLane(const Self& me, std::span<const Rival> all) {
    constexpr double dt = kPhysicsStep;
    // The lane follows the car that is being passed; from the line it starts right at the goal.
    lane_ = blend_ < 0.02 && blendGoal_ > 0 ? laneGoal_ : approach(lane_, laneGoal_, 0.9 * dt);
    // Sideways motion uses the same grip as cornering, so little of it is left in a bend. The move between line and lane
    // is a damped motion with bounded lateral speed and acceleration, which keeps the car from swinging past the goal.
    const double cornering = me.v * me.v * std::abs(plan_.survey().at(me.s + 0.4 * me.v).curvature);
    // Around an obstacle, and at walking pace, the move may be much quicker.
    const bool urgent = mode_ == Mode::Pass && std::ranges::any_of(all, [&](const Rival& r) { return r.index == target_ && r.along < kObstacleSpeed; });
    const double push = std::clamp((urgent ? 0.95 : 0.7) * (0.92 * RacingPlan::kLateral - cornering), 0.9, urgent ? 6.0 : 3.2);
    const double pace = urgent ? 3.0 : 0.7 + 0.045 * std::min(me.v, 45.0);
    const double span = std::max(std::abs(lane_ - plan_.offset(me.s + 0.4 * me.v)), 0.5);
    const double stiffness = urgent ? 3.6 : 2.6;
    const double wanted = (blendGoal_ - blend_) * stiffness * stiffness - 2 * stiffness * blendSpeed_;
    blendSpeed_ = std::clamp(blendSpeed_ + std::clamp(wanted, -push / span, push / span) * dt, -pace / span, pace / span);
    blend_ = std::clamp(blend_ + blendSpeed_ * dt, 0.0, 1.0);
    if ((blend_ == 0 && blendSpeed_ < 0) || (blend_ == 1 && blendSpeed_ > 0)) blendSpeed_ = 0;

    const double half = plan_.survey().at(me.s + 0.3 * me.v).halfWidth;
    const bool obstacle = std::ranges::any_of(all, [&](const Rival& r) { return r.along < kObstacleSpeed && r.ahead > -12 && r.gap(me.halfLength) < 40; });
    const double edge = half - me.halfWidth - kEdgeRoom + (obstacle ? kVerge : 0.0);
    double low = -edge, high = edge;
    for (const Rival& r : all) {
        const double closing = me.v - r.along;
        const double reach = me.halfLength + r.halfLength + 1.0 + std::min(std::abs(closing) * 0.35, 6.0);
        if (std::abs(r.ahead) > reach) continue;
        const double apart = r.halfWidth + me.halfWidth + (r.along < kObstacleSpeed ? 0.2 : 0.55 * profile_.sideClearance);
        // A car straight ahead or behind is not alongside yet.
        if (std::abs(r.lateral - me.lateral) < 0.55 * (r.halfWidth + me.halfWidth) && std::abs(r.ahead) > me.halfLength + r.halfLength) continue;
        // A car on one side needs its own width to the edge as well.
        const double shared = r.along < kObstacleSpeed ? edge : half - 2 * r.halfWidth - kSharedEdge - me.halfWidth;
        if (r.lateral > me.lateral) high = std::min({high, r.lateral - apart, shared});
        else low = std::max({low, r.lateral + apart, -shared});
    }
    if (low > high) low = high = 0.5 * (low + high);
    // The limits move smoothly, so that a car dropping out of sight does not cause a jerk.
    const double rate = (1.6 + 0.03 * me.v) * dt;
    low_ = low > low_ ? approach(low_, low, 2.5 * rate) : approach(low_, low, rate);
    high_ = high < high_ ? approach(high_, high, 2.5 * rate) : approach(high_, high, rate);
}

// ---------------------------------------------------------------- speed

double AiDriver::targetSpeed(const Self& me, std::span<const Rival> all) {
    const double early = std::max(profile_.brakingMargin - lateBraking_ * (me.s > mistakeFrom_ - 40 && me.s < mistakeTo_ ? 1.0 : 0.0), -2.0) * sq(me.v / 27.78);
    const double here = me.s + 0.03 * me.v;
    double v = std::min(plan_.speed(here), plan_.speed(here + early));
    const double line = plan_.offset(me.s);
    if (blend_ > 0.02 || line < low_ - 0.05 || line > high_ + 0.05) {
        // Off the line the corners are tighter or wider: look ahead over the braking distance.
        constexpr double step = 5;
        std::array<double, 48> limits;
        const auto count = std::min(std::size_t((me.v * me.v / (2 * 7.0) + 25) / step), limits.size());
        double next = RacingPlan::kTopSpeed;
        for (std::size_t i = count; i-- > 0;) {
            const double s = me.s + double(i) * step, k = pathCurvature(s);
            next = std::min(kOffLine * plan_.cornerSpeed(s, k, pathLateral(s)), std::sqrt(next * next + 2 * step * std::max(plan_.brakingLimit(s, next, k), 1.0)));
            limits[i] = next;
        }
        const auto limitAt = [&](double d) {
            const double u = std::clamp(d / step, 0.0, double(count - 1) - 1e-6);
            const auto i = std::size_t(u);
            return lerp(limits[i], limits[i + 1], u - double(i));
        };
        v = std::min(limitAt(0.03 * me.v), limitAt(0.03 * me.v + early));
    }
    // Drifting towards the outer edge with the steering at its limit: only a lower speed brings the car back.
    const RoadSurvey::Node road = plan_.survey().at(me.s + 0.2 * me.v);
    const double outwards = road.curvature > 0 ? -1 : 1;
    const double room = road.halfWidth - me.halfWidth - outwards * (me.lateral + 0.7 * me.v * me.slope);
    v -= std::max(v - me.v + 5.0, 0.0) * saturation_ * (1 - smoothstep(-0.3, 0.9, room));
    for (const Rival& r : all) {
        if (r.ahead <= 0) continue;
        const double gap = r.gap(me.halfLength), closing = me.v - r.along;
        const double touching = r.halfWidth + me.halfWidth + 0.15;
        const double onPath = std::abs(r.lateral + r.across * 0.3 - pathLateral(me.s + r.ahead)), now = std::abs(r.lateral - me.lateral);
        if (gap < 0) {
            // Side by side with the nose of the other car ahead: give way only when squeezed.
            if (now < touching && r.ahead > 0.4 * (me.halfLength + r.halfLength)) v = std::min(v, std::max(r.along - 1.5, 0.0));
            continue;
        }
        if (mode_ == Mode::Pass && r.index == target_ && r.along < kObstacleSpeed) {
            // Around an obstacle the speed follows from the sideways distance that is still missing.
            const double missing = touching - now;
            if (missing <= 0) continue;
            v = std::min(v, gap < roomToTurn(missing) ? 0.0 : std::max(r.along, 0.0) + gap / (0.85 * std::sqrt(missing)));
            continue;
        }
        if (onPath > touching) {
            if (now > touching) continue;
            // The way past is free once the car has moved over; brake only when there is no time for that.
            const double sideways = (touching - now) / (1.0 + 0.055 * std::min(me.v, 45.0)) + 0.25;
            if (closing <= 0 || gap / closing > sideways) continue;
        }
        // Behind a standing car some room is needed to steer around it.
        const double keep = r.along < 1.5 ? 5.0 : 1.3 + 0.045 * r.along;
        const double limit = std::sqrt(sq(std::max(r.along, 0.0)) + 2 * kFollowBraking * std::max(gap - keep, 0.0));
        v = std::min(v, gap < keep ? std::max(r.along - 0.8, 0.0) : limit);
    }
    return v;
}

double AiDriver::steering(const Vehicle& car, const Self& me) {
    // Tracking with a preview: path curvature plus a correction that removes the lateral error at the preview point.
    const double lag = 0.16 * me.v, rest = 1.6 + 0.38 * me.v, preview = lag + rest;
    const double axis = plan_.survey().at(me.s + 0.4 * preview).curvature, path = pathCurvature(me.s + 0.10 * me.v + 0.5);
    const double wanted = pathLateral(me.s + preview);
    // The car answers with a delay: during that time it keeps its present curvature.
    const double slope = me.slope + lag * (me.curvature - axis);
    const double predicted = me.lateral + lag * me.slope + 0.5 * lag * lag * (me.curvature - axis) + rest * slope + 0.5 * rest * rest * (path - axis);
    const double limit = lerp(0.28, 0.16, smoothstep(4.0, 12.0, me.v));
    const double curvature = std::clamp(path + 2 * 0.80 * (wanted - predicted) / (rest * rest), -limit, limit);
    const double wheelbase = car.config().front.position - car.config().rear.position;
    const double direct = std::atan(curvature * wheelbase) / car.config().maxSteer, assisted = me.v * curvature / car.maxYawRate();
    return std::clamp(lerp(direct, assisted, smoothstep(3.5, 10.0, me.v)), -1.0, 1.0);
}

// ---------------------------------------------------------------- recovery

AiDriver::Decision AiDriver::recover(const Vehicle& car, const Self& me, std::span<const Rival> all) {
    constexpr double dt = kPhysicsStep;
    Decision d;
    troubleTime_ += dt;
    reverseTime_ += dt;

    // Where to go: towards the middle of the road, or around a car that blocks the way.
    const double half = plan_.survey().at(me.s + 4).halfWidth - me.halfWidth - kEdgeRoom + kVerge;
    double goal = 0.4 * plan_.offset(me.s + 8), blockedBy = 1e9, room = 0;
    for (const Rival& r : all) {
        const double apart = r.halfWidth + me.halfWidth + 0.3;
        if (r.ahead <= 0 || r.gap(me.halfLength) > 9 || std::abs(r.lateral - goal) > apart || r.along > 4) continue;
        const double right = half - (r.lateral + apart), left = (r.lateral - apart) + half;
        goal = right > left + 0.6 * (me.lateral < r.lateral ? 1 : -1) ? r.lateral + apart : r.lateral - apart;
        const double missing = apart - 0.15 - std::abs(r.lateral - me.lateral);
        if (missing > 0 && r.gap(me.halfLength) < blockedBy) blockedBy = r.gap(me.halfLength), room = roomToTurn(missing);
    }
    goal = std::clamp(goal, -half, half);
    const double heading = std::clamp((goal - me.lateral) * 0.22, -0.55, 0.55);  // wanted angle to the road

    if (mode_ == Mode::Reverse) {
        const double travelled = std::abs(me.s - reverseFrom_);
        const bool blockedBehind = std::ranges::any_of(all, [&](const Rival& r) {
            return r.ahead < 0 && r.gap(me.halfLength) < 1.2 && std::abs(r.lateral - me.lateral) < r.halfWidth + me.halfWidth + 0.2;
        });
        const bool hit = std::ranges::any_of(car.impacts(), [&](const ImpactEvent& e) { return dot(e.point - car.state().position, car.forward()) < 0; });
        // Straight back along the road: reversing with the nose turned aside would undo the sideways progress.
        const double straight = blockedBy < 1e8 ? 0.0 : heading;
        const bool ready = std::abs(me.headingError - straight) < radians(14.0) && blockedBy > room + 2.2 && reverseTime_ > 0.9;
        if (reverseTime_ > 4.0 || travelled > 9.0 || (hit && reverseTime_ > 0.6) || blockedBehind || ready) {
            mode_ = Mode::Rejoin;
            reverseTime_ = 0;
        } else {
            // In reverse the nose swings against the steering.
            d.controls.brake = reverseTime_ < 0.25 ? 0.0 : 0.75;
            d.controls.steer = std::clamp(2.2 * (me.headingError - straight), -1.0, 1.0);
            return d;
        }
    }
    // Forwards at walking pace until the car points along the road and the way is free.
    d.controls.steer = std::clamp(2.0 * (heading - me.headingError), -1.0, 1.0);
    const bool wallAhead = std::ranges::any_of(car.impacts(), [&](const ImpactEvent& e) { return dot(e.point - car.state().position, car.forward()) > 0; });
    const double pace = std::abs(me.headingError) > radians(50.0) || blockedBy < 8 ? 4.0 : 9.0;
    const bool stop = blockedBy < std::max(0.75 * room, 0.5);
    d.controls.throttle = me.v < pace && !stop ? 0.5 : 0.0;
    d.controls.brake = stop && me.v > 0.3 ? 0.8 : 0.0;
    if ((wallAhead && me.v < 1.0 && reverseTime_ > 0.5) || (me.v < 0.5 && reverseTime_ > 1.2)) {
        mode_ = Mode::Reverse;
        reverseFrom_ = me.s;
        reverseTime_ = 0;
        ++attempts_;
    }
    if (std::abs(me.headingError - heading) < radians(20.0) && me.v > 3.5 && blockedBy > 1e8) {
        mode_ = Mode::Line;
        // Carry on from where the car is instead of cutting back to the line at once.
        lane_ = laneGoal_ = me.lateral;
        blend_ = 1;
        blendGoal_ = blendSpeed_ = 0;
        stuckTime_ = troubleTime_ = reverseTime_ = 0;
        attempts_ = 0;
        abandoned_ = 0;
    }
    if (attempts_ > 3 || troubleTime_ > 16) d.requestReset = true;
    return d;
}

// ---------------------------------------------------------------- one tick

AiDriver::Decision AiDriver::drive(const Vehicle& car, const Situation& situation) {
    constexpr double dt = kPhysicsStep;
    observe(situation.cars);
    Decision out;
    if (situation.sinceStart < launchDelay_ && !situation.finished) {
        out.controls.throttle = situation.sinceStart < 0 ? 0.0 : 0.3;
        return out;
    }

    const CarView& view = situation.cars[situation.self];
    const TrackFrame frame = track_->frame(view.s);
    const DVec3 forward = car.forward();
    Self me;
    me.s = lastS_ += wrapDelta(view.s, wrap(lastS_, plan_.survey().length()), plan_.survey().length());
    me.lateral = view.lateral;
    me.v = std::max(car.forwardSpeed(), 0.0);
    me.halfLength = 0.5 * (car.config().hull.tailZ - car.config().hull.noseZ);
    me.halfWidth = car.config().hull.halfWidth;
    me.headingError = std::atan2(dot(forward, frame.right), dot(forward, frame.tangent));
    me.curvature = me.v > 4 ? std::clamp(-dot(car.state().angularVelocity, car.up()) / me.v, -0.1, 0.1) : 0.0;
    me.slope = view.along > 3 ? view.across / view.along : std::tan(std::clamp(me.headingError, -1.2, 1.2));
    hereS_ = me.s;
    hereV_ = me.v;
    abandoned_ = std::max(abandoned_ - dt, 0.0);
    updateMistakes(me, situation.lap);

    // Decisions use what the driver saw a moment ago, the emergency reaction below uses the present.
    std::array<Rival, kMaxCars> now, seen;
    const std::size_t count = rivals(me, situation.self, situation.cars, now);
    const std::span<const Rival> present{now.data(), count};
    judgePace(me, present);
    sinceDecision_ += dt;
    if (mode_ != Mode::Reverse && mode_ != Mode::Rejoin && sinceDecision_ >= profile_.latency) {
        sinceDecision_ = 0;
        const auto delay = std::min(std::uint64_t(profile_.latency / dt), ticks_ - 1);
        const auto& past = history_[(ticks_ - 1 - delay) % history_.size()];
        const std::size_t pastCount = rivals(me, situation.self, past, seen);
        // Positions are carried forward to the present with the speeds seen then.
        for (std::size_t i = 0; i < pastCount; ++i) seen[i].ahead += seen[i].along * double(delay) * dt, seen[i].lateral += seen[i].across * double(delay) * dt;
        decide(me, {seen.data(), pastCount}, situation.sinceStart);
    }
    if (situation.finished && mode_ != Mode::Reverse && mode_ != Mode::Rejoin) {
        // A finished car keeps right and slows down, clear of those who are still racing.
        mode_ = Mode::Cooldown;
        laneGoal_ = plan_.survey().at(me.s + me.v).halfWidth - me.halfWidth - 0.45;
        blendGoal_ = 1;
    }
    updateLane(me, present);

    // Trouble: standing still without a reason, pointing the wrong way or a gate left behind.
    const bool waiting = std::ranges::any_of(present, [&](const Rival& r) { return r.ahead > 0 && r.gap(me.halfLength) < 6 && r.along > 1 && std::abs(r.lateral - me.lateral) < r.halfWidth + me.halfWidth + 0.3; });
    const bool turned = std::abs(me.headingError) > radians(65.0) && me.v < 6;
    stuckTime_ = (length(car.state().velocity) < kStuckSpeed && !waiting) || turned ? stuckTime_ + dt : std::max(stuckTime_ - 2 * dt, 0.0);
    if (mode_ != Mode::Reverse && mode_ != Mode::Rejoin && stuckTime_ > (turned ? 0.7 : 1.5)) {
        mode_ = turned && std::abs(me.lateral) < frame.halfWidth - 3.5 ? Mode::Rejoin : Mode::Reverse;
        reverseFrom_ = me.s;
        reverseTime_ = 0;
        attempts_ = 0;
        troubleTime_ = 0;
    }
    if (mode_ == Mode::Reverse || mode_ == Mode::Rejoin) {
        out = recover(car, me, present);
        out.requestReset = out.requestReset && !situation.finished;
        return out;
    }
    if (situation.gateMissed && me.v < 3 && !situation.finished) out.requestReset = true;

    out.controls.steer = steering(car, me);
    saturation_ += ((std::abs(car.state().steer) > 0.96 && me.v > 12 ? 1.0 : 0.0) - saturation_) * damp(5.0, dt);
    double wantedSpeed = std::max(targetSpeed(me, present), 0.0);
    if (mode_ == Mode::Cooldown) wantedSpeed = std::min(wantedSpeed, kCooldownSpeed);
    wantedSpeed_ = wantedSpeed;
    wantedLateral_ = pathLateral(me.s + 3.0 + 0.36 * me.v);

    const double error = wantedSpeed - me.v;
    // The plan already knows how hard this place needs braking; the error only corrects it.
    const double planned = mode_ == Mode::Line && blend_ < 0.02 ? std::max(plan_.deceleration(me.s + 0.08 * me.v, me.v), 0.0) / RacingPlan::kBraking : 0.0;
    if (error < 0.6 && (planned > 0.08 || error < -0.5)) out.controls.brake = saturate(0.92 * planned - 0.30 * std::min(error + 0.3, 0.6));
    // Brakes and cornering share the grip of the tyres.
    const double turning = std::min(me.v * me.v * std::abs(pathCurvature(me.s + 0.1 * me.v)) / RacingPlan::kLateral, 0.97);
    out.controls.brake = std::min(out.controls.brake, std::clamp(1.2 * std::sqrt(1 - turning * turning), 0.2, 1.0));
    if (out.controls.brake < 0.03) {
        out.controls.brake = 0;
        out.controls.throttle = saturate(0.34 + error * 0.55);
        // Gentle on the throttle while the tyres are busy with the corner, and off it when the tail steps out.
        const double cornering = std::min(me.v * me.v * std::abs(pathCurvature(me.s + 0.1 * me.v)) / RacingPlan::kLateral, 0.96);
        const double traction = RacingPlan::kTraction * std::sqrt(1 - cornering * cornering), engine = std::min(RacingPlan::kPower / std::max(me.v, 4.0), 7.8);
        out.controls.throttle = std::min(out.controls.throttle, std::clamp((1.0 + profile_.throttleCaution) * traction / engine, 0.2, 1.0));
        out.controls.throttle *= 1 - smoothstep(0.5 * profile_.throttleCaution, 1.5 * profile_.throttleCaution, std::abs(car.slipAngle()));
    }
    // Emergency: everybody reacts at once, whatever the skill.
    for (const Rival& r : present) {
        const double gap = r.gap(me.halfLength), closing = me.v - r.along;
        if (r.ahead <= 0 || gap < 0 || closing < 2 || std::abs(r.lateral - me.lateral) > r.halfWidth + me.halfWidth + 0.05) continue;
        const double time = gap / closing, needed = closing / (2 * 8.0) + 0.12;
        if (time < needed) {
            out.controls.brake = std::max(out.controls.brake, saturate(1.6 - time / needed));
            out.controls.throttle = 0;
        }
    }
    return out;
}

}  // namespace kromka
