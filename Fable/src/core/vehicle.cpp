#include "vehicle.h"

namespace hr {

VehiclePose interpolate(const VehiclePose& a, const VehiclePose& b, float t) {
    VehiclePose r;
    r.pos = lerp(a.pos, b.pos, t);
    r.rot = nlerp(a.rot, b.rot, t);
    for (int i = 0; i < 4; ++i) {
        r.suspLen[i] = lerpf(a.suspLen[i], b.suspLen[i], t);
        r.spin[i] = lerpf(a.spin[i], b.spin[i], t);
    }
    r.steer = lerpf(a.steer, b.steer, t);
    return r;
}

Vec3 Vehicle::hardpointLocal(int i) const {
    bool front = i < 2;
    float x = front ? P.cgToFront : -(P.wheelbase - P.cgToFront);
    float z = (front ? P.trackFront : P.trackRear) * 0.5f * ((i & 1) ? 1.0f : -1.0f);
    float y = -(P.cgHeight - P.wheelRadius) + P.staticLength;
    return {x, y, z};
}

Vec3 Vehicle::wheelCenterLocal(int i, float suspLen) const {
    Vec3 h = hardpointLocal(i);
    h.y -= suspLen;
    return h;
}

float Vehicle::staticLoad(int i) const {
    float rearShare = P.cgToFront / P.wheelbase;
    float axle = P.mass * 9.81f * (i < 2 ? 1.0f - rearShare : rearShare);
    return axle * 0.5f;
}

Mat3 Vehicle::invInertiaWorld() const {
    const Mat3 R = toMat3(rot);
    return R * Mat3::diag(1.0f / P.inertia.x, 1.0f / P.inertia.y, 1.0f / P.inertia.z) * transpose(R);
}

float Vehicle::torqueAt(float r) const {
    const int n = VehicleParams::kTorquePoints;
    if (r <= P.torqueRpm[0]) return P.torqueNm[0];
    for (int i = 0; i + 1 < n; ++i)
        if (r <= P.torqueRpm[i + 1]) {
            float t = (r - P.torqueRpm[i]) / (P.torqueRpm[i + 1] - P.torqueRpm[i]);
            return lerpf(P.torqueNm[i], P.torqueNm[i + 1], t);
        }
    return P.torqueNm[n - 1];
}

float Vehicle::driveRatio() const {
    if (gear >= 1) return P.gears[gear - 1] * P.finalDrive;
    return -P.reverseGear * P.finalDrive;
}

VehiclePose Vehicle::pose() const {
    VehiclePose p;
    p.pos = pos;
    p.rot = rot;
    for (int i = 0; i < 4; ++i) { p.suspLen[i] = wheel[i].suspLen; p.spin[i] = wheel[i].spin; }
    p.steer = steer;
    return p;
}

void Vehicle::reset(const Track& track, float s, float d) {
    TrackSample f = track.frameAt(s);
    resetAt(f.pos + f.right * d + f.up * (Track::profileHeight(f, d) + P.cgHeight), quatFromBasis(f.tangent, f.up));
    trackHint = track.nearestSample(pos, -1);
}

void Vehicle::resetAt(Vec3 cgPos, Quat orientation) {
    pos = cgPos;
    rot = orientation;
    vel = {};
    angVel = {};
    for (int i = 0; i < 4; ++i) {
        wheel[i] = WheelState{};
        wheel[i].suspLen = P.staticLength;
    }
    steer = throttle = brake = handbrake = 0.0f;
    gear = 1;
    rpm = P.idleRpm;
    shiftTimer = 0.0f;
    sinceShift = 1.0f;
    reverseTimer = 0.0f;
    tcFactor = 1.0f;
    impact = ImpactEvent{};
    carImpact = ImpactEvent{};
    impactAccum = 0.0f;
    wallTouch = false;
    trackHint = 0;
    lastGoodPos_ = pos;
    lastGoodRot_ = rot;
}

void Vehicle::setKinematic(const Track& track, float s, float d, float speed, float dt) {
    TrackSample f = track.frameAt(s);
    pos = f.pos + f.right * d + f.up * (Track::profileHeight(f, d) + P.cgHeight);
    rot = quatFromBasis(f.tangent, f.up);
    vel = f.tangent * speed;
    angVel = {};
    steer = clampf(std::atan(P.wheelbase * f.curvature), -P.steerLock, P.steerLock);
    Mat3 R = toMat3(rot);
    for (int i = 0; i < 4; ++i) {
        WheelState& w = wheel[i];
        w.suspLen = P.staticLength;
        w.angVel = speed / P.wheelRadius;
        w.spin = std::fmod(w.spin + w.angVel * dt, kTwoPi);
        w.contact = true;
        w.slipNorm = w.slipRatio = w.slipAngle = w.slipSpeed = 0.0f;
        w.load = staticLoad(i);
        w.contactPos = pos + R * (wheelCenterLocal(i, w.suspLen) - Vec3{0, P.wheelRadius, 0});
        w.contactNormal = f.up;
        w.surface = Surface::Asphalt;
    }
    gear = 3;
    rpm = clampf(speed / P.wheelRadius * P.gears[2] * P.finalDrive * 60.0f / kTwoPi, P.idleRpm, P.redlineRpm);
    throttle = 0.4f;
    brake = 0.0f;
    trackHint = track.nearestSample(pos, trackHint < 0 ? -1 : trackHint, 40);
}

void Vehicle::applyImpulse(Vec3 impulse, Vec3 r, const Mat3& invI) {
    vel += impulse * (1.0f / P.mass);
    angVel += invI * cross(r, impulse);
}

// ------------------------------------------------------------------------------------------
void Vehicle::step(const IGround& track, const DriverInput& in, float dt, bool hold) {
    impact.valid = false;
    carImpact.valid = false;
    wallTouch = false;
    impactAccum *= std::exp(-6.0f * dt);

    const Mat3 R = toMat3(rot);
    const Vec3 fwd = R.col(0), upv = R.col(1), rgt = R.col(2);
    const float fwdSpeed = dot(vel, fwd);
    const float speedAbs = length(vel);

    // ---------------------------------------------------------------- pedals, direction logic
    float thrTarget = 0.0f, brkTarget = 0.0f;
    if (in.analog) {
        // analog drivers command the pedals directly and select reverse explicitly at a standstill
        thrTarget = saturate(in.throttle);
        brkTarget = saturate(in.brakePedal);
        reverseTimer = 0.0f;
        if (std::fabs(fwdSpeed) < 0.6f && !hold) {
            if (gear >= 1 && in.reverse) { gear = -1; shiftTimer = P.shiftTime; sinceShift = 0.0f; }
            else if (gear < 0 && !in.reverse) { gear = 1; shiftTimer = P.shiftTime; sinceShift = 0.0f; }
        }
    } else if (gear >= 1) {
        thrTarget = in.gas ? 1.0f : 0.0f;
        brkTarget = in.brake ? 1.0f : 0.0f;
        if (in.brake && !in.gas && std::fabs(fwdSpeed) < 0.6f && !hold) {
            reverseTimer += dt;
            if (reverseTimer >= P.reverseHold) { gear = -1; reverseTimer = 0.0f; shiftTimer = P.shiftTime; sinceShift = 0.0f; }
        } else {
            reverseTimer = 0.0f;
        }
    } else {
        thrTarget = in.brake ? 1.0f : 0.0f;   // S drives backwards
        brkTarget = in.gas ? 1.0f : 0.0f;     // W brakes first...
        if (in.gas && !in.brake && std::fabs(fwdSpeed) < 0.6f) {   // ...then selects first gear
            gear = 1; shiftTimer = P.shiftTime; sinceShift = 0.0f;
        }
    }
    throttle = moveToward(throttle, thrTarget, (thrTarget > throttle ? P.throttleRise : P.throttleFall) * dt);
    brake = moveToward(brake, brkTarget, (brkTarget > brake ? P.brakeRise : P.brakeFall) * dt);
    handbrake = moveToward(handbrake, in.handbrake ? 1.0f : 0.0f, 14.0f * dt);

    // ---------------------------------------------------------------- steering
    {
        float steerIn = in.analog ? clampf(in.steer, -1.0f, 1.0f) : (in.right ? 1.0f : 0.0f) - (in.left ? 1.0f : 0.0f);
        float limit = std::min(P.steerLock, 1.6f * P.wheelbase * P.steerLatAccel / std::max(speedAbs * speedAbs, 1.0f) + 0.05f);
        // slide angle at the front axle: the driver may counter-steer up to the velocity direction
        Vec3 vFront = vel + cross(angVel, R * Vec3{P.cgToFront, 0.0f, 0.0f});
        float beta = 0.0f;
        if (fwdSpeed > 2.0f) beta = std::atan2(dot(vFront, rgt), std::max(dot(vFront, fwd), 2.0f));
        float hi = clampf(limit + std::max(beta, 0.0f), 0.0f, P.steerLock);
        float lo = clampf(-limit + std::min(beta, 0.0f), -P.steerLock, 0.0f);
        // caster: released front wheels trail the direction of travel once the car is sliding
        float trail = clampf(beta * P.casterGain * smoothstep(0.06f, 0.16f, std::fabs(beta)), -P.steerLock, P.steerLock);
        float target = steerIn > 0.0f ? hi : (steerIn < 0.0f ? lo : trail);
        float rate = steerIn != 0.0f ? P.steerRate : P.steerReturn;
        if (in.analog) {   // a wheel angle inside the same speed-dependent limits a keyboard driver gets
            target = clampf(steerIn * P.steerLock, lo, hi);
            rate = P.steerRate;
        }
        if (steerIn != 0.0f && steer * steerIn < 0.0f) rate *= 1.8f;   // quicker when reversing lock
        if (std::fabs(beta) > 0.1f) rate = std::max(rate, P.steerSlideRate);
        steer = moveToward(steer, target, rate * dt);
    }

    // ---------------------------------------------------------------- suspension geometry
    const float minLen = P.staticLength - P.maxCompression;
    const float maxLen = P.staticLength + P.maxDroop;
    SurfaceHit hits[4];
    bool hasHit[4];
    for (int i = 0; i < 4; ++i) {
        Vec3 hp = pos + R * hardpointLocal(i);
        const float lead = 0.5f;
        hasHit[i] = track.raycast(hp + upv * lead, -upv, maxLen + P.wheelRadius + lead, hits[i]);
        float len = maxLen;
        if (hasHit[i]) {
            len = hits[i].t - lead - P.wheelRadius - hits[i].bump;
            if (len > maxLen) { hasHit[i] = false; len = maxLen; }
            if (len < minLen - 0.03f) len = minLen - 0.03f;
        }
        wheel[i].suspLen = len;
        wheel[i].contact = hasHit[i];
    }

    // ---------------------------------------------------------------- drivetrain
    sinceShift += dt;
    if (shiftTimer > 0.0f) shiftTimer -= dt;
    const float ratio = driveRatio();
    const bool engaged = shiftTimer <= 0.0f && handbrake < 0.5f && !hold;
    const float wAxle = 0.5f * (wheel[kRL].angVel + wheel[kRR].angVel);
    const float rpmWheels = wAxle * ratio * 60.0f / kTwoPi;
    {   // traction control (allows more slip while the car is deliberately sideways)
        float rearSlip = std::max(wheel[kRL].slipRatio, wheel[kRR].slipRatio) * (gear >= 1 ? 1.0f : -1.0f);
        float bodySlip = std::atan2(std::fabs(dot(vel, rgt)), std::max(std::fabs(fwdSpeed), 3.0f));
        float allow = P.tcSlip + 0.55f * saturate((bodySlip - 0.10f) / 0.25f);
        float target = rearSlip > allow ? clampf(1.0f - (rearSlip - allow) / 0.30f, 0.2f, 1.0f) : 1.0f;
        tcFactor += (target - tcFactor) * std::min(1.0f, (target < tcFactor ? 30.0f : 7.0f) * dt);
    }
    float axleTorque = 0.0f;
    if (engaged) {
        float launch = P.idleRpm + (P.launchRpm - P.idleRpm) * throttle;
        bool slipping = rpmWheels < launch;   // clutch / converter slip at low road speed
        float target = std::max(std::max(rpmWheels, launch), P.idleRpm);
        rpm += (target - rpm) * std::min(1.0f, 22.0f * dt);
        float thr = throttle * tcFactor;
        float brakeT = P.engineBrakeNm + P.engineBrakePerRpm * rpm;
        float T;
        if (rpm > P.limiterRpm) T = -brakeT;                 // fuel cut at the limiter
        else T = thr * torqueAt(rpm) - (slipping ? 0.0f : (1.0f - thr) * brakeT);
        axleTorque = T * ratio * P.efficiency;
    } else {
        float target = P.idleRpm + (6200.0f - P.idleRpm) * throttle;
        rpm += (target - rpm) * std::min(1.0f, (target > rpm ? 7.0f : 3.5f) * dt);
    }
    if (gear >= 1 && engaged && sinceShift > 0.45f) {   // automatic gearbox
        float upThr = lerpf(3900.0f, 6950.0f, throttle);
        float downThr = brake > 0.3f ? 3600.0f : lerpf(1500.0f, 4500.0f, throttle);
        float rpmRoad = fwdSpeed / P.wheelRadius * ratio * 60.0f / kTwoPi;
        if (gear < 6 && rpmWheels > upThr && rpmRoad > upThr * 0.82f) {
            gear++; shiftTimer = P.shiftTime; sinceShift = 0.0f;
        } else if (gear > 1 && rpmWheels < downThr) {
            float newRpm = rpmWheels * P.gears[gear - 2] / P.gears[gear - 1];
            if (newRpm < 6500.0f) { gear--; shiftTimer = P.shiftTime; sinceShift = 0.0f; }
        }
    }
    float driveT[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float engineI = engaged ? 0.5f * P.engineInertia * ratio * ratio : 0.0f;
    {   // limited-slip differential on the rear axle
        float dW = wheel[kRL].angVel - wheel[kRR].angVel;
        float lockT = P.lsdPreload + P.lsdLock * std::fabs(axleTorque) * 0.5f;
        float Tl = clampf(P.lsdStiff * dW, -lockT, lockT);
        float stable = 0.25f * (P.wheelInertia + engineI) * std::fabs(dW) / dt;   // never overshoot equal speeds
        Tl = clampf(Tl, -stable, stable);
        driveT[kRL] = axleTorque * 0.5f - Tl;
        driveT[kRR] = axleTorque * 0.5f + Tl;
    }

    // ---------------------------------------------------------------- wheel forces
    Vec3 force{0.0f, -P.mass * 9.81f, 0.0f};
    Vec3 torque{};
    float springN[4];
    for (int i = 0; i < 4; ++i) {
        bool front = i < 2;
        float k = front ? P.springFront : P.springRear;
        float c = front ? P.damperFront : P.damperRear;
        float x = wheel[i].suspLen;
        springN[i] = 0.0f;
        if (!hasHit[i]) continue;
        float freeLen = P.staticLength + staticLoad(i) / k;
        Vec3 rc = hits[i].pos - pos;
        Vec3 vc = vel + cross(angVel, rc);
        float vn = dot(vc, hits[i].normal);   // > 0: body moving away from the ground
        float Fs = k * (freeLen - x) - c * vn;
        if (x < minLen + 0.02f) Fs += P.bumpStop * (minLen + 0.02f - x);
        springN[i] = Fs;
    }
    for (int axle = 0; axle < 2; ++axle) {   // anti-roll bars
        int l = axle * 2, r = l + 1;
        float karb = axle == 0 ? P.antiRollFront : P.antiRollRear;
        float diff = (wheel[r].suspLen - wheel[l].suspLen) * karb;   // left more compressed -> diff > 0
        if (hasHit[l]) springN[l] += diff;
        if (hasHit[r]) springN[r] -= diff;
    }
    // stability assist: a slide that is still growing beyond escAngle is opposed by braking the
    // front wheel on the side the car is sliding towards (yaw moment through tyre force only)
    float escT[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (fwdSpeed > 6.0f && !hold) {
        float beta = std::atan2(dot(vel, rgt), fwdSpeed);
        float yawRate = dot(angVel, upv);
        float predicted = beta + P.escYawGain * yawRate;       // beta grows with +yaw rate
        float over = std::fabs(predicted) - P.escAngle * clampf(26.0f / std::max(fwdSpeed, 1.0f), 0.4f, 1.0f);   // tighter at speed
        if (over > 0.0f && beta * predicted > 0.0f) {
            float amount = saturate(over / 0.30f);
            escT[predicted < 0.0f ? kFL : kFR] = amount * P.escTorque;
        }
    }
    const float tanPeak = std::tan(P.peakSlipAngle);
    for (int i = 0; i < 4; ++i) {
        WheelState& w = wheel[i];
        bool front = i < 2, driven = !front;
        float I = P.wheelInertia + (driven ? engineI : 0.0f);
        // --- torques that do not depend on the contact
        float wv = w.angVel + driveT[i] / I * dt;
        float N = hasHit[i] ? clampf(springN[i], 0.0f, staticLoad(i) * 5.0f) : 0.0f;
        // standing water is a continuous modifier of the asphalt, not a separate surface type
        Surface baseSurface = hasHit[i] ? hits[i].surface : Surface::Asphalt;
        if (baseSurface == Surface::WetAsphalt) baseSurface = Surface::Asphalt;
        const SurfaceParams& sp = surfaceParams(baseSurface);
        const float waterMm = N > 0.0f ? hits[i].waterMm : 0.0f, damp = N > 0.0f ? hits[i].wet : 0.0f;
        float patchSpeed = 0.0f;   // speed of the contact patch over the ground
        Vec3 patchVel{};
        if (N > 0.0f) {
            Vec3 vcp = vel + cross(angVel, hits[i].pos - pos);
            patchVel = vcp - hits[i].normal * dot(vcp, hits[i].normal);
            patchSpeed = length(patchVel);
        }
        {   // the tread picks water up in a pool and dries again while it rolls on dry asphalt
            const WaterParams& W = waterParams();
            float target = waterMm > 0.05f ? 1.0f : damp * 0.7f;
            if (N > 0.0f && target > w.tyreWet) w.tyreWet += (target - w.tyreWet) * std::min(1.0f, W.tyreWetRate * dt);
            else w.tyreWet -= (w.tyreWet - (N > 0.0f ? target : 0.0f)) * std::min(1.0f, (W.tyreDryBase + W.tyreDryPerSpeed * std::fabs(w.angVel) * P.wheelRadius) * dt);
        }
        float hydro = 0.0f;
        const float wetF = wetGripFactor(damp, waterMm, patchSpeed, N > 0.0f ? N / staticLoad(i) : 1.0f, w.tyreWet, &hydro);
        const float axleGrip = front ? 1.0f : P.rearGripScale;
        const float loadF = N > 0.0f ? clampf(1.0f - P.loadSensitivity * (N / staticLoad(i) - 1.0f), 0.70f, 1.12f) : 1.0f;
        const float mux = P.muLong * sp.grip * loadF * axleGrip * wetF, muy = P.muLat * sp.grip * loadF * axleGrip * wetF;
        // ABS / EBD (service brake only): the brake torque never exceeds what the tyre can carry
        // next to its current lateral use, so a fully pressed brake key keeps the car steerable.
        float brakeT = brake * P.brakeForce * (front ? P.brakeBiasFront : 1.0f - P.brakeBiasFront) * 0.5f * P.wheelRadius;
        {
            float sy = std::tan(std::fabs(w.slipAngle)) / tanPeak;
            float share = std::sqrt(std::max(1.0f - sqr(std::min(sy, 1.0f)) * 0.85f, 0.06f));
            float cap = mux * N * P.wheelRadius * share * (front ? P.absUse : P.absUseRear);
            float applied = speedAbs > 2.5f ? std::min(brakeT, cap) : brakeT;
            w.abs = brakeT > 1.0f ? applied / brakeT : 1.0f;
            brakeT = applied + std::min(escT[i], 0.7f * mux * N * P.wheelRadius);   // never locks the wheel
        }
        if (!front) brakeT += handbrake * P.handbrakeTorque;
        if (hold) brakeT += 6000.0f;
        float fricT = brakeT + sp.rolling * N * P.wheelRadius;
        float dw = fricT / I * dt;   // friction can stop the wheel but never reverse it
        float reserve = 0.0f;        // unused (static) part of the friction torque when the wheel is held, Nm
        if (std::fabs(wv) <= dw) { reserve = (dw - std::fabs(wv)) * I / dt; wv = 0.0f; }
        else wv -= dw * signf(wv);

        w.load = N;
        w.fx = w.fy = 0.0f;
        w.slipNorm = w.slipRatio = w.slipAngle = w.slipSpeed = 0.0f;
        w.waterMm = waterMm;
        w.hydro = hydro;
        w.gripFactor = wetF;
        w.waterDrag = 0.0f;
        if (N > 0.0f) {
            const SurfaceHit& h = hits[i];
            float delta = front ? steer : 0.0f;
            Vec3 wf = fwd * std::cos(delta) + rgt * std::sin(delta);
            Vec3 n = h.normal;
            Vec3 f = normalize(wf - n * dot(wf, n), fwd);
            Vec3 s = cross(f, n);
            Vec3 rc = h.pos - pos;
            Vec3 vc = vel + cross(angVel, rc);
            float vx = dot(vc, f), vy = dot(vc, s);
            float vref = std::max(std::fabs(vx), P.lowSpeed);
            float slipFree = wv * P.wheelRadius - vx;   // slip speed if the tyre transmitted nothing
            float sxn = slipFree / vref / P.peakSlipRatio;
            float syn = -vy / vref / tanPeak;
            float keep = lerpf(sp.slideKeep, 0.72f, saturate(std::max(damp * 0.5f, waterMm / 3.0f)));
            auto shape = [&](float sg) {   // rises to 1 at the peak slip, then decays to 'keep'
                if (sg <= 1.0f) return sg * (1.5f - 0.5f * sg * sg);
                return keep + (1.0f - keep) / (1.0f + sqr((sg - 1.0f) / P.slideFalloff));
            };
            // force that would restore pure rolling within this step (a held wheel must first
            // overcome the static reserve of its brake)
            float fxZero = I * slipFree / (P.wheelRadius * P.wheelRadius * dt) + signf(slipFree) * reserve / P.wheelRadius;
            // "grip regime": the tyre can supply that force below its friction peak, so the wheel
            // is rolling again at the end of the step (unconditionally stable at any speed)
            bool gripRegime = std::fabs(fxZero) <= mux * N;
            // In the grip regime the tyre settles at the slip whose force equals fxZero: invert the
            // rising part of the curve, y = 1.5 s - 0.5 s^3  ->  s = 2 sin(asin(y) / 3).
            float sxe = sxn;
            if (gripRegime) {
                float y = std::min(std::fabs(fxZero) / std::max(mux * N, 1e-3f), 1.0f);
                sxe = signf(fxZero) * 2.0f * std::sin(std::asin(y) / 3.0f);
            }
            float sg = std::sqrt(sxe * sxe + syn * syn);
            float Fx = 0.0f, Fy = 0.0f;
            if (sg > 1e-6f) {
                float F = shape(sg) / sg;
                Fx = mux * N * F * sxe;
                Fy = muy * N * F * syn;
            }
            if (gripRegime && std::fabs(Fx) > std::fabs(fxZero)) Fx = fxZero;
            float tyreT = -Fx * P.wheelRadius;   // reaction on the wheel
            if (reserve > 0.0f) {
                float excess = std::max(0.0f, std::fabs(tyreT) - reserve);
                wv += signf(tyreT) * excess / I * dt;
            } else {
                wv += tyreT / I * dt;
            }

            Vec3 Ft = f * Fx + s * Fy;
            Vec3 tangential = vc - n * dot(vc, n);
            Vec3 Fdrag = tangential * (-sp.drag);
            if (waterMm > 0.0f && patchSpeed > 0.2f) {   // pushing water out of the way: acts at this wheel only
                w.waterDrag = waterDragForce(waterMm, patchSpeed) * saturate(N / (0.25f * staticLoad(i)));
                Fdrag += patchVel * (-w.waterDrag / patchSpeed);
            }
            Vec3 Fn = n * N;
            force += Fn + Ft + Fdrag;
            torque += cross(rc, Fn + Fdrag) + cross(rc + n * P.forceHeight, Ft);

            w.fx = Fx; w.fy = Fy;
            w.slipRatio = sxe * P.peakSlipRatio;
            w.slipAngle = std::atan(syn * tanPeak);
            w.slipNorm = sg;
            w.slipSpeed = std::sqrt(sqr(wv * P.wheelRadius - vx) + vy * vy);
            w.contactPos = h.pos; w.contactNormal = n; w.contactVel = vc;
            w.rollDir = f; w.sideDir = s;
            w.surface = h.surface; w.wet = h.wet;
            w.trackS = h.s; w.trackD = h.d;
        }
        w.angVel = wv;
        w.spin = std::fmod(w.spin + wv * dt, kTwoPi);
    }

    // ---------------------------------------------------------------- aerodynamics
    if (speedAbs > 0.05f) force += vel * (-0.5f * P.airDensity * P.dragArea * speedAbs);
    {
        float down = 0.5f * P.airDensity * P.liftArea * fwdSpeed * fwdSpeed;
        Vec3 fF = upv * (-down * P.aeroFront), fR = upv * (-down * (1.0f - P.aeroFront));
        Vec3 rF = R * Vec3{P.cgToFront, 0.0f, 0.0f}, rR = R * Vec3{-(P.wheelbase - P.cgToFront), 0.0f, 0.0f};
        force += fF + fR;
        torque += cross(rF, fF) + cross(rR, fR);
    }

    // ---------------------------------------------------------------- integrate velocities
    const Mat3 Rt = transpose(R);
    const Mat3 invI = R * Mat3::diag(1.0f / P.inertia.x, 1.0f / P.inertia.y, 1.0f / P.inertia.z) * Rt;
    if (hold) {
        vel = {};
        angVel = {};
    } else {
        vel += force * (dt / P.mass);
        Vec3 wl = Rt * angVel;
        Vec3 Lw = R * Vec3{P.inertia.x * wl.x, P.inertia.y * wl.y, P.inertia.z * wl.z};
        angVel += invI * (torque - cross(angVel, Lw)) * dt;
    }

    // ---------------------------------------------------------------- body vs barriers
    trackHint = track.nearestSample(pos, trackHint, 8);
    if (!hold) {
        const float hx = P.halfLength, hz = P.halfWidth, hy = -0.12f;
        const float xo = P.cgToFront - P.wheelbase * 0.5f;   // geometric centre offset
        const float roofY = P.bodyHeight - P.cgHeight - 0.03f, cornerX = hx - 0.19f, cornerZ = hz - 0.17f;
        const Vec3 hull[10] = {
            {xo + hx - 0.04f, hy, -hz + 0.17f}, {xo + hx - 0.04f, hy, hz - 0.17f},
            {xo + hx - 0.65f, hy, -hz},         {xo + hx - 0.65f, hy, hz},
            {xo, hy, -hz},                      {xo, hy, hz},
            {xo - hx + 0.70f, hy, -hz},         {xo - hx + 0.70f, hy, hz},
            {xo - hx + 0.05f, hy, -hz + 0.15f}, {xo - hx + 0.05f, hy, hz - 0.15f}};
        bool touched = false;
        for (int iter = 0; iter < 2; ++iter)
            for (const Vec3& hl : hull) {
                Vec3 r = R * hl;
                WallHit wh;
                if (!track.collideWalls(pos + r, trackHint, wh)) continue;
                touched = true;
                Vec3 n = wh.normal;
                wallTouch = true;
                wallNormal = n;
                Vec3 vp = vel + cross(angVel, r);
                float vn = dot(vp, n);
                if (vn < 0.0f) {
                    float e = -vn > 1.0f ? P.wallRestitution : 0.0f;   // no bounce at low approach speed
                    float kn = 1.0f / P.mass + dot(n, cross(invI * cross(r, n), r));
                    float jn = -(1.0f + e) * vn / kn;
                    applyImpulse(n * jn, r, invI);
                    vp = vel + cross(angVel, r);
                    Vec3 vt = vp - n * dot(vp, n);
                    float vtl = length(vt);
                    if (vtl > 1e-3f) {
                        Vec3 t = vt * (1.0f / vtl);
                        float kt = 1.0f / P.mass + dot(t, cross(invI * cross(r, t), r));
                        float jt = std::min(vtl / kt, P.wallFriction * jn);
                        applyImpulse(t * (-jt), r, invI);
                    }
                    float dv = jn / P.mass;
                    if (!impact.valid || dv > impact.deltaV) {
                        impact.valid = true; impact.pos = pos + r; impact.normal = n;
                        impact.deltaV = dv; impact.slideSpeed = vtl; impact.type = wh.type;
                    }
                    impactAccum += dv;
                }
                // positional correction only: never converted into velocity
                float corr = std::min(std::max(wh.depth - 0.01f, 0.0f) * 0.6f, 0.25f);
                pos += n * corr;
            }
        if (touched) wallContacts++;

        // chassis corners / roof against the ground (bottoming out, roll-over)
        const Vec3 body[8] = {{xo + cornerX, -0.30f, -cornerZ}, {xo + cornerX, -0.30f, cornerZ}, {xo - cornerX, -0.28f, -cornerZ}, {xo - cornerX, -0.28f, cornerZ},
                              {xo + 0.25f, roofY, -0.52f},  {xo + 0.25f, roofY, 0.52f},  {xo - 0.95f, roofY - 0.06f, -0.52f},  {xo - 0.95f, roofY - 0.06f, 0.52f}};
        for (const Vec3& bl : body) {
            Vec3 r = R * bl;
            Vec3 p = pos + r;
            SurfaceHit gh;
            if (!track.raycast(p + Vec3{0.0f, 1.2f, 0.0f}, {0.0f, -1.0f, 0.0f}, 1.8f, gh)) continue;
            float depth = gh.pos.y - p.y;
            if (depth <= 0.0f) continue;
            Vec3 n = gh.normal;
            Vec3 vp = vel + cross(angVel, r);
            float vn = dot(vp, n);
            if (vn < 0.0f) {
                float kn = 1.0f / P.mass + dot(n, cross(invI * cross(r, n), r));
                float jn = -vn / kn;
                applyImpulse(n * jn, r, invI);
                vp = vel + cross(angVel, r);
                Vec3 vt = vp - n * dot(vp, n);
                float vtl = length(vt);
                if (vtl > 1e-3f) {
                    Vec3 t = vt * (1.0f / vtl);
                    float kt = 1.0f / P.mass + dot(t, cross(invI * cross(r, t), r));
                    applyImpulse(t * (-std::min(vtl / kt, 0.6f * jn)), r, invI);
                }
            }
            pos += n * std::min(depth * 0.5f, 0.1f);
        }
    }

    // ---------------------------------------------------------------- integrate pose
    float vmag = length(vel);
    if (vmag > 130.0f) vel *= 130.0f / vmag;
    float wmag = length(angVel);
    if (wmag > 14.0f) angVel *= 14.0f / wmag;
    {   // static friction at rest: a braked car that has all but stopped is held (no creep)
        bool braked = (brake > 0.5f || handbrake > 0.5f) && throttle < 0.05f;
        bool grounded = wheel[0].contact && wheel[1].contact && wheel[2].contact && wheel[3].contact;
        if (braked && grounded && vmag < 0.15f && wmag < 0.12f) restTimer_ += dt; else restTimer_ = 0.0f;
        if (restTimer_ > 0.2f) {
            Vec3 n = normalize(wheel[0].contactNormal + wheel[1].contactNormal + wheel[2].contactNormal + wheel[3].contactNormal);
            vel = n * dot(vel, n);           // keep only the suspension (normal) motion
            angVel = angVel - n * dot(angVel, n);
        }
    }
    if (!hold) {
        pos += vel * dt;
        rot = integrate(rot, angVel, dt);
    }
    if (!isFinite(pos) || !isFinite(vel) || !isFinite(angVel) || !std::isfinite(rot.w)) {
        fault = true;
        vel = {};
        angVel = {};
        if (!isFinite(pos) || !std::isfinite(rot.w)) { Vec3 p = lastGoodPos_; Quat q = lastGoodRot_; resetAt(p, q); }
    } else if ((++goodCounter_ & 63u) == 0u) {
        lastGoodPos_ = pos;
        lastGoodRot_ = rot;
    }
}

}  // namespace hr
