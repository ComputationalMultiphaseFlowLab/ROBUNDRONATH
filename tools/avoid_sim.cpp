// Offline test of obstacle avoidance as it runs now: avoider.h (the decisions, on the remote's computer) driving a simulated
// ROBU that carries out its steps like RCBot3 (ROBU3B: turns and back-ups end on the encoders, a close reading stops it),
// with Wi-Fi delays between, in a simulated room (sonar beam, wheels and coasting as calibrated on ROBU).
//   make AVOID_SIM && ./avoid_sim.exe <world 0-2 fixed, 3+ random> [seconds 180] [camera 0/1] [one-way delay ms 5]
//                                     [real sonar 0/1, default 1]
// Real sonar (as on ROBU, 2026-12-25): a wall met at a shallow angle sends the echo away, so the sensor
// hears nothing from it (only from its corners); turns slip by +-15%, left turns 8% short.
#include <iostream>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <vector>
#include <random>
using namespace std;
#include "../main/avoider.h"

struct Seg { double x1, y1, x2, y2; };
vector<Seg> walls;
void box(double x, double y, double w, double h) {
	walls.push_back({x, y, x + w, y}); walls.push_back({x + w, y, x + w, y + h});
	walls.push_back({x + w, y + h, x, y + h}); walls.push_back({x, y + h, x, y});
}
bool real_sonar = true;
const double SPECULAR_DEG = 40;   // echoes come back from walls met within this of square on
// cm to the nearest wall along angle a (rad); sonar: only walls that send an echo back
double ray(double x, double y, double a, bool sonar = false) {
	double best = 1e9, dx = cos(a), dy = sin(a);
	for (auto& s : walls) {
		double ex = s.x2 - s.x1, ey = s.y2 - s.y1, den = dx * ey - dy * ex;
		if (fabs(den) < 1e-12) continue;
		double t = ((s.x1 - x) * ey - (s.y1 - y) * ex) / den, u = ((s.x1 - x) * dy - (s.y1 - y) * dx) / den;
		if (!(t > 0 && u >= 0 && u <= 1) || t >= best) continue;
		if (sonar && real_sonar) {
			double len = hypot(ex, ey), inc = acos(fabs(dx * ey - dy * ex) / len) * 180 / M_PI;   // from square on
			double from_end = min(u, 1 - u) * len;
			if (inc > SPECULAR_DEG && from_end > 3) { best = min(best, 1e8); continue; }   // blocks, but no echo
		}
		best = t;
	}
	return best >= 1e8 ? 1e9 : best;
}
double seg_dist(double px, double py, const Seg& s) {
	double ex = s.x2 - s.x1, ey = s.y2 - s.y1, t = ((px - s.x1) * ex + (py - s.y1) * ey) / (ex * ex + ey * ey);
	t = max(0.0, min(1.0, t));
	return hypot(px - s.x1 - t * ex, py - s.y1 - t * ey);
}
bool use_camera = false;
std::mt19937 rng_cam(3);
double edges_per_s(double pwm, bool left) {   // calibration curve (forward ~ backward)
	static const double P[] = {360, 450, 550, 700}, L[] = {0, 85, 122, 124}, R[] = {0, 68, 110, 110};
	const double* v = left ? L : R;
	if (pwm < 370) return 0;
	for (int i = 0; i < 3; i++) if (pwm <= P[i + 1]) return v[i] + (v[i + 1] - v[i]) * (pwm - P[i]) / (P[i + 1] - P[i]);
	return v[3];
}
int main(int argc, char** argv) {
	int world = argc > 1 ? atoi(argv[1]) : 0;
	use_camera = argc > 3 && atoi(argv[3]);
	double T = argc > 2 ? atof(argv[2]) : 180;
	double lat_ms = argc > 4 ? atof(argv[4]) : 5;   // one-way Wi-Fi delay (ms), jittered
	real_sonar = argc > 5 ? atoi(argv[5]) != 0 : true;
	mt19937 rng(world + 7);
	normal_distribution<double> noise(0, 0.5);
	box(0, 0, 300, 250);                                  // room 3 m x 2.5 m (cm)
	if (world == 0) { box(120, 90, 40, 40); box(220, 180, 30, 70); }
	if (world == 1) { box(0, 100, 180, 8); box(230, 0, 8, 140); box(60, 180, 25, 25); }   // walls: a corridor maze
	if (world == 2) { walls.clear(); box(0, 0, 80, 300); }   // narrow corridor 80 cm
	if (world >= 3) {   // random furniture, keeping the start free
		uniform_real_distribution<double> U(0, 1);
		for (int k = 0; k < 6; k++) {
			double w = 15 + 50 * U(rng), h = 15 + 50 * U(rng), bx = U(rng) * (300 - w), by = U(rng) * (250 - h);
			if (bx < 90 && by < 80) { k--; continue; }
			box(bx, by, w, h);
		}
	}
	double x = world == 2 ? 40 : 60, y = world == 2 ? 30 : 40, th = M_PI / 2 * (world == 2 ? 1 : 0.3);
	const double TRACK = 13.3, MMPE = 0.51, R_BOT = 9, DT = 0.002;
	exponential_distribution<double> jitter(1.0 / std::max(0.1, lat_ms * 0.4));
	auto delay = [&]() { return (unsigned)lround(lat_ms * 0.6 + jitter(rng)); };
	Avoider av;
	av.log = nullptr;
	// ROBU's side
	double vl = 0, vr = 0, accl = 0, accr = 0;
	long el = 0, er = 0;
	int cur_dir = 0; double cur_pwm = 0, cam = 90;
	unsigned pings = 0, ping_t = 0, next_ping = 0; double sample = -1; bool ping_busy = false; unsigned ping_done = 0, ping_start = 0; double ping_val = 0;
	unsigned head_still_since = 0; double still_pan = -1;
	struct Step { unsigned at; int goal, dir, speed, balance, pan, coast; double limit, stop; };
	struct Tele { unsigned at, ms, pings, ping_t; double cm; long el, er; int pan, dir, done, why; };
	vector<Step> to_robu; vector<Tele> to_mac;
	Step cmd = {0, -1, 0, 0, 0, 90, 0, 0, 0};
	bool brain_on = false, counting = false, ended = false; int goal = -1; long gel = 0, ger = 0, rate_e = 0; unsigned rate_t = 0, last_tele = 0, brain_rx = 0;
	double edge_rate = 0; int done_goal = -1, done_why = 0; unsigned seen_pings = 0;
	// the Mac's side
	unsigned mac_pings = 0; int mac_done = -1; unsigned robu_clock = 0;
	int close_calls = 0, hits = 0; bool was_hit_count = false; double near_ms = 0;
	int collisions = 0; double minclear = 1e9, dist_cm = 0; long states[6] = {0}; int reflex = 0, limits = 0;
	bool started = false;
	for (unsigned now = 2; now < T * 1000; now += 2) {
		// ---- ROBU ----
		while (!to_robu.empty() && to_robu.front().at <= now) {   // commands arrive
			Step s = to_robu.front(); to_robu.erase(to_robu.begin());
			brain_rx = now;
			if (s.goal < 0) { brain_on = false; continue; }
			brain_on = true;
			if (s.goal != goal) { goal = s.goal; counting = false; ended = false; }
			cmd = s;
		}
		if (brain_on && now - brain_rx > 300) brain_on = false;
		if (!ping_busy && now >= next_ping) {
			ping_busy = true; ping_start = now;
			double a = th + (cam - 90) * M_PI / 180, d = 1e9;
			for (double o = -12; o <= 12; o += 3) d = min(d, ray(x, y, a + o * M_PI / 180, true) / cos(o * M_PI / 180 * 0.5));
			ping_val = d > 400 ? 500 : d + noise(rng);
			ping_done = now + (unsigned)(d > 400 ? 30 : d * 0.058) + 1;
		}
		if (ping_busy && now >= ping_done) { ping_busy = false; sample = ping_val; ping_t = ping_start; pings++; next_ping = now + 40; }
		bool fresh = pings != seen_pings; seen_pings = pings;
		if (now - rate_t >= 50) { if (rate_t) edge_rate = (el + er - rate_e) / 2.0 / ((now - rate_t) / 1000.0); rate_e = el + er; rate_t = now; }
		bool tele_now = fresh && brain_on;
		if (brain_on && !ended && cmd.dir) {
			if (!counting && cur_dir == cmd.dir) { counting = true; gel = el; ger = er; }
			double done = counting ? ((el - gel) + (er - ger)) / 2.0 : 0;
			int why = 0;
			if (cmd.limit > 0 && counting && done + edge_rate * cmd.coast / 1000.0 >= cmd.limit) why = 1;
			else if (cmd.stop > 0 && cmd.dir == 1 && fresh && sample >= 0 && sample < 500 && fabs(cam - 90) < 2 &&
			         (int)(ping_t - head_still_since) >= 60 && sample < cmd.stop) why = 2;
			if (why) { ended = true; done_goal = goal; done_why = why; tele_now = true; if (why == 2) reflex++; else limits++; }
		}
		int tdir = brain_on ? (ended ? 0 : cmd.dir) : 0, tspeed = cmd.speed, tbal = brain_on ? cmd.balance : 0;
		double tpan = brain_on ? cmd.pan : 90;
		if (brain_on && (tele_now || now - last_tele >= 20)) {
			last_tele = now;
			to_mac.push_back({now + delay(), now, pings, ping_t, sample, el, er, (int)lround(cam), cur_dir, done_goal, done_why});
		}
		if (!started && now >= 20) {   // the first telemetry (before the first step) wakes the Mac
			to_mac.push_back({now + delay(), now, pings, ping_t, sample, el, er, (int)lround(cam), cur_dir, done_goal, done_why});
		}
		// head, straight at 400 deg/s
		double hstep = 400 * DT, dp = tpan - cam;
		cam += dp > hstep ? hstep : dp < -hstep ? -hstep : dp;
		if (fabs(cam - still_pan) > 0.05) { still_pan = cam; head_still_since = now; }
		// motors, ramping as RCBot3
		double want = tdir ? tspeed : 0;
		if (cur_dir != tdir) {
			if (cur_pwm > 300) cur_pwm -= 8000 * DT;
			else { cur_pwm = 0; if (tdir) cur_pwm = min(want, 300.0); cur_dir = tdir; }
		} else if (cur_dir) {
			if (cur_pwm < want) cur_pwm = min(want, cur_pwm + 3000 * DT); else cur_pwm = max(want, cur_pwm - 8000 * DT);
		}
		int n = tbal; double strong = cur_pwm * pow(1.05, abs(n));
		double pl = n > 0 ? strong : cur_pwm, pr = n < 0 ? strong : cur_pwm;
		if (pl > 1024) { pr = pr * 1024 / pl; pl = 1024; } if (pr > 1024) { pl = pl * 1024 / pr; pr = 1024; }
		int sl = (cur_dir == 2 || cur_dir == 4) ? -1 : 1, sr = (cur_dir == 3 || cur_dir == 4) ? -1 : 1;
		double tl = cur_dir ? sl * edges_per_s(pl, true) : 0, tr = cur_dir ? sr * edges_per_s(pr, false) : 0;
		static double slip = 1; static int slip_dir = 0;
		if ((cur_dir == 2 || cur_dir == 3) && slip_dir != cur_dir && real_sonar) {   // a new spin: its own slip
			slip = (1 + uniform_real_distribution<double>(-0.15, 0.15)(rng)) * (cur_dir == 2 ? 0.92 : 1);
		}
		slip_dir = cur_dir;
		double spin = cur_dir == 2 || cur_dir == 3 ? 0.75 * slip : 1;
		tl *= spin; tr *= spin;
		double taul = cur_dir ? 0.08 : 0.25, taur = cur_dir ? 0.08 : 0.09;
		vl += (tl - vl) * (1 - exp(-DT / taul)); vr += (tr - vr) * (1 - exp(-DT / taur));
		if (!cur_dir && fabs(vl) < 8) vl = 0; if (!cur_dir && fabs(vr) < 8) vr = 0;
		double dl = vl * DT * MMPE, dr = vr * DT * MMPE;
		double nx = x + (dl + dr) / 2 * cos(th), ny = y + (dl + dr) / 2 * sin(th);
		bool hit = false;
		for (auto& s : walls) if (seg_dist(nx, ny, s) < R_BOT) hit = true;
		static bool was_hit = false;
		if (hit && !was_hit) printf("%7.2f COLLISION state %d dir %d pwm %.0f cam %.0f at (%.0f,%.0f) heading %.0f; front ray %.0f\n", now/1000.0, av.code(), cur_dir, cur_pwm, cam, x, y, fmod(th*180/M_PI+3600,360), ray(x,y,th));
		was_hit = hit;
		if (!hit) { x = nx; y = ny; dist_cm += fabs(dl + dr) / 2; } else collisions++;
		th += (dr - dl) / TRACK;
		accl += fabs(vl * DT); accr += fabs(vr * DT);
		while (accl >= 1) { accl -= 1; el++; } while (accr >= 1) { accr -= 1; er++; }
		double c = 1e9; for (auto& s : walls) c = min(c, seg_dist(x, y, s)); minclear = min(minclear, c);
		static bool close_now = false;
		if (c - R_BOT < 3 && !close_now) close_calls++;
		close_now = c - R_BOT < 5 ? (close_now || c - R_BOT < 3) : false;
		if (c - R_BOT < 10) near_ms += 2;
		if (hit && !was_hit_count) hits++;
		was_hit_count = hit;
		// ---- the Mac ----
		while (!to_mac.empty() && to_mac.front().at <= now) {
			Tele t = to_mac.front(); to_mac.erase(to_mac.begin());
			robu_clock = t.ms;
			if (!started) { started = true; mac_done = t.done; mac_pings = t.pings; av.start(t.ms); }
			bool f = t.pings != mac_pings; mac_pings = t.pings;
			if (t.done >= 0 && t.done != mac_done) { mac_done = t.done; av.robu_done(t.done, t.why, t.ms); }
			av.step(t.ms, f, t.cm, t.ping_t, t.el, t.er, t.pan, t.dir);
			if (!av.on()) { printf("avoider stopped at %.1f s\n", now / 1000.0); T = 0; break; }
			to_robu.push_back({now + delay(), av.goal, av.dir, av.speed, av.balance, av.pan, av.coast_ms, av.limit_edges, av.stop_cm});
		}
		// camera on the Mac: a frame 150 ms old analysed every 100 ms, from a still head
		static unsigned last_vis = 0, body_turn = 0;
		if (cur_dir >= 2) body_turn = now;
		if (use_camera && started && now - last_vis >= 100) {
			last_vis = now;
			unsigned rnow = robu_clock + 3;
			av.vision_seen(rnow);
			if (now - head_still_since >= (unsigned)VISION_STILL_MS && now - body_turn >= (unsigned)VISION_STILL_MS) {   // as rc_remote3
				double ang[32], rg[32];
				for (int i = 0; i < 32; i++) {
					double a = 26.75 - (i + 0.5) * 53.5 / 32;
					double r = ray(x, y, th + (cam - 90 + a) * M_PI / 180);
					ang[i] = a; rg[i] = r > 300 ? -1 : r + noise(rng_cam) * 2;
				}
				av.vision(rnow, cam, ang, rg, 32);
			}
		}
		if (started) states[av.code()]++;
	}
	double steps = std::max(1L, states[0] + states[1] + states[2] + states[3] + states[4] + states[5]);
	printf("world %d: travelled %.1f m, collision steps %d, closest wall %.1f cm (body radius %.0f); ROBU ended %d steps itself (%d close readings)\n", world, dist_cm / 100, collisions, minclear, R_BOT, limits + reflex, reflex);
	printf("hits %d, close calls (within 3 cm) %d, time within 10 cm of a wall %.0f%%\n", hits, close_calls, 100.0 * near_ms / (steps * 2));
	printf("time: driving %.0f%%, stopping %.0f%%, scanning %.0f%%, turning %.0f%%, backing %.0f%%\n",
	       100.0*states[1]/steps, 100.0*states[2]/steps, 100.0*states[3]/steps, 100.0*states[4]/steps, 100.0*states[5]/steps);
}
