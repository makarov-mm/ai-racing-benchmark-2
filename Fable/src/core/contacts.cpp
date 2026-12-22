#include "contacts.h"

#include <algorithm>

namespace hr {

namespace {

Vec2 xz(Vec3 v) { return {v.x, v.z}; }

bool pointInBox(const CarBox& b, Vec2 p, float tol) {
    Vec2 r = p - b.c;
    return std::fabs(dot(r, b.fwd)) <= b.hx + tol && std::fabs(dot(r, b.side)) <= b.hz + tol;
}

void corners(const CarBox& b, Vec2 out[4]) {
    out[0] = b.c + b.fwd * b.hx + b.side * b.hz;
    out[1] = b.c + b.fwd * b.hx - b.side * b.hz;
    out[2] = b.c - b.fwd * b.hx - b.side * b.hz;
    out[3] = b.c - b.fwd * b.hx + b.side * b.hz;
}

}  // namespace

CarBox carBoxAt(const Vehicle& v, Vec3 cgPos) {
    CarBox b;
    Vec3 f = v.forward();
    Vec2 fh = normalize(Vec2{f.x, f.z});
    if (fh.x == 0.0f && fh.y == 0.0f) fh = {1.0f, 0.0f};   // nose straight up or down: any horizontal axis will do
    b.fwd = fh;
    b.side = {-fh.y, fh.x};
    Vec3 centre = cgPos + rotate(v.rot, Vec3{v.P.cgToFront - v.P.wheelbase * 0.5f, 0.0f, 0.0f});
    b.c = xz(centre);
    b.y = centre.y;
    b.hx = v.P.halfLength;
    b.hz = v.P.halfWidth;
    return b;
}
CarBox carBox(const Vehicle& v) { return carBoxAt(v, v.pos); }

bool boxOverlap(const CarBox& a, const CarBox& b, Vec2& normal, float& depth, Vec2& point) {
    if (std::fabs(a.y - b.y) > 1.15f) return false;      // one car above the other (stacked road sections, roll-over)
    const Vec2 d = b.c - a.c;
    const Vec2 axes[4] = {a.fwd, a.side, b.fwd, b.side};
    float best = 1e9f;
    Vec2 bestAxis{1.0f, 0.0f};
    for (const Vec2& ax : axes) {
        float ra = a.hx * std::fabs(dot(a.fwd, ax)) + a.hz * std::fabs(dot(a.side, ax));
        float rb = b.hx * std::fabs(dot(b.fwd, ax)) + b.hz * std::fabs(dot(b.side, ax));
        float dist = dot(d, ax);
        float overlap = ra + rb - std::fabs(dist);
        if (overlap <= 0.0f) return false;
        if (overlap < best) {
            best = overlap;
            bestAxis = dist >= 0.0f ? ax : -ax;
        }
    }
    normal = bestAxis;
    depth = best;
    // contact point: the corners of each box that lie inside the other one
    Vec2 ca[4], cb[4], sum{0.0f, 0.0f};
    corners(a, ca);
    corners(b, cb);
    int n = 0;
    for (const Vec2& p : cb) if (pointInBox(a, p, 0.02f)) { sum = sum + p; ++n; }
    for (const Vec2& p : ca) if (pointInBox(b, p, 0.02f)) { sum = sum + p; ++n; }
    if (n > 0) {
        point = sum * (1.0f / static_cast<float>(n));
    } else {
        // edges cross without a contained corner: middle of the overlap along the tangent, on the touching face
        Vec2 t{-normal.y, normal.x};
        float ta = a.hx * std::fabs(dot(a.fwd, t)) + a.hz * std::fabs(dot(a.side, t));
        float tb = b.hx * std::fabs(dot(b.fwd, t)) + b.hz * std::fabs(dot(b.side, t));
        float off = dot(d, t);
        float lo = std::max(-ta, off - tb), hi = std::min(ta, off + tb);
        float ra = a.hx * std::fabs(dot(a.fwd, normal)) + a.hz * std::fabs(dot(a.side, normal));
        point = a.c + t * ((lo + hi) * 0.5f) + normal * (ra - depth * 0.5f);
    }
    return true;
}

int solveCarContacts(Vehicle* const* cars, int count, const Vec3* prevPos, float dt, ContactEvent* events, int maxEvents) {
    (void)dt;
    int written = 0;
    auto record = [&](const ContactEvent& e) {
        if (!events || maxEvents <= 0) return;
        if (written < maxEvents) { events[written++] = e; return; }
        int weakest = 0;
        for (int k = 1; k < written; ++k) if (events[k].impulse < events[weakest].impulse) weakest = k;
        if (e.impulse > events[weakest].impulse) events[weakest] = e;
    };

    // ---- swept test: a pair that moved far relative to each other during this step is checked at
    // intermediate positions; if they would have passed through each other, both are taken back
    // to the first overlapping position and resolved there.
    bool sweptPair[kMaxCars][kMaxCars] = {};
    for (int i = 0; i < count; ++i)
        for (int j = i + 1; j < count; ++j) {
            Vehicle &A = *cars[i], &B = *cars[j];
            Vec3 rel = (B.pos - prevPos[j]) - (A.pos - prevPos[i]);
            float moved = std::sqrt(rel.x * rel.x + rel.z * rel.z);
            if (moved < 0.40f) continue;
            if (length(B.pos - A.pos) > A.P.halfLength + B.P.halfLength + moved + 1.0f) continue;
            Vec2 n, p;
            float depth;
            if (boxOverlap(carBox(A), carBox(B), n, depth, p) && dot(n, xz(prevPos[j] - prevPos[i])) > 0.0f) continue;   // ordinary contact, not passed through
            int steps = std::min(24, static_cast<int>(std::ceil(moved / 0.22f)));
            for (int k = 1; k < steps; ++k) {
                float f = static_cast<float>(k) / static_cast<float>(steps);
                Vec3 pa = lerp(prevPos[i], A.pos, f), pb = lerp(prevPos[j], B.pos, f);
                if (boxOverlap(carBoxAt(A, pa), carBoxAt(B, pb), n, depth, p)) {
                    A.pos = pa;
                    B.pos = pb;
                    sweptPair[i][j] = true;
                    break;
                }
            }
        }

    const int kIterations = 4;
    float accum[kMaxCars][kMaxCars] = {};   // accumulated normal impulse per pair
    for (int it = 0; it < kIterations; ++it)
        for (int i = 0; i < count; ++i)
            for (int j = i + 1; j < count; ++j) {
                Vehicle &A = *cars[i], &B = *cars[j];
                if (lengthSq(B.pos - A.pos) > sqr(A.P.halfLength + B.P.halfLength + A.P.halfWidth + B.P.halfWidth)) continue;
                Vec2 n2, p2;
                float depth;
                if (!boxOverlap(carBox(A), carBox(B), n2, depth, p2)) continue;
                const Vec3 n{n2.x, 0.0f, n2.y};
                const Vec3 t{-n2.y, 0.0f, n2.x};
                // the impulse acts at the height of each centre of mass: yaw torque, no roll / pitch kick
                Vec3 ra{p2.x - A.pos.x, 0.0f, p2.y - A.pos.z}, rb{p2.x - B.pos.x, 0.0f, p2.y - B.pos.z};
                const Mat3 ia = A.invInertiaWorld(), ib = B.invInertiaWorld();
                const float ima = 1.0f / A.P.mass, imb = 1.0f / B.P.mass;
                Vec3 rel = (B.vel + cross(B.angVel, rb)) - (A.vel + cross(A.angVel, ra));
                float vn = dot(rel, n);
                float jn = 0.0f;
                if (vn < 0.0f) {
                    float e = (it == 0 && -vn > 1.5f) ? std::min(A.P.carRestitution, B.P.carRestitution) : 0.0f;
                    float kn = ima + imb + dot(n, cross(ia * cross(ra, n), ra)) + dot(n, cross(ib * cross(rb, n), rb));
                    jn = -(1.0f + e) * vn / kn;
                    Vec3 J = n * jn;
                    A.vel -= J * ima;
                    A.angVel -= ia * cross(ra, J);
                    B.vel += J * imb;
                    B.angVel += ib * cross(rb, J);
                    accum[i][j] += jn;
                    // friction along the contact face
                    rel = (B.vel + cross(B.angVel, rb)) - (A.vel + cross(A.angVel, ra));
                    float vt = dot(rel, t);
                    float kt = ima + imb + dot(t, cross(ia * cross(ra, t), ra)) + dot(t, cross(ib * cross(rb, t), rb));
                    float mu = 0.5f * (A.P.carFriction + B.P.carFriction);
                    float jt = clampf(-vt / kt, -mu * jn, mu * jn);
                    Vec3 Jt = t * jt;
                    A.vel -= Jt * ima;
                    A.angVel -= ia * cross(ra, Jt);
                    B.vel += Jt * imb;
                    B.angVel += ib * cross(rb, Jt);
                }
                // positional correction, never turned into velocity. A car that is already against a
                // barrier on the side it would be pushed to does not move: the other one gives way.
                float corr = std::min(std::max(depth - 0.008f, 0.0f) * 0.55f, 0.18f);
                if (corr > 0.0f) {
                    float wa = ima, wb = imb;
                    if (A.wallTouch && dot(A.wallNormal, n) > 0.3f) wa = 0.0f;     // A would be pushed along -n, into its wall
                    if (B.wallTouch && dot(B.wallNormal, n) < -0.3f) wb = 0.0f;
                    if (wa + wb <= 0.0f) { wa = ima; wb = imb; }
                    A.pos -= n * (corr * wa / (wa + wb));
                    B.pos += n * (corr * wb / (wa + wb));
                }
                if (it == 0) {
                    ContactEvent ev;
                    ev.a = i; ev.b = j;
                    ev.pos = Vec3{p2.x, 0.5f * (A.pos.y + B.pos.y), p2.y};
                    ev.normal = n;
                    ev.impulse = jn;
                    ev.closingSpeed = vn < 0.0f ? -vn : 0.0f;
                    ev.depth = depth;
                    ev.swept = sweptPair[i][j];
                    record(ev);
                    A.carContacts++;
                    B.carContacts++;
                    float dva = jn * ima, dvb = jn * imb;
                    Vec3 slide = (B.vel - A.vel) - n * dot(B.vel - A.vel, n);
                    if (jn > 0.0f && (!A.carImpact.valid || dva > A.carImpact.deltaV)) {
                        A.carImpact.valid = true; A.carImpact.pos = ev.pos; A.carImpact.normal = -n; A.carImpact.deltaV = dva; A.carImpact.slideSpeed = length(slide);
                    }
                    if (jn > 0.0f && (!B.carImpact.valid || dvb > B.carImpact.deltaV)) {
                        B.carImpact.valid = true; B.carImpact.pos = ev.pos; B.carImpact.normal = n; B.carImpact.deltaV = dvb; B.carImpact.slideSpeed = length(slide);
                    }
                    A.impactAccum += dva;
                    B.impactAccum += dvb;
                }
            }
    (void)accum;
    return written;
}

}  // namespace hr
