#pragma once
// 车辆公开状态 → 发动机声输入。游戏与 stage3/sound_test 共用，只读 sa::Vehicle，不假设扭矩曲线或断油方式的细节。
#include "SAEngineSynth.h"
#include "SAVehicleModel.h"

namespace sas
{
inline EngineIn mapEngine(const sa::Vehicle& V, double throttle, double brake, float ramp)
{
	EngineIn e; const double t = V.gear < 0 ? brake : throttle, r = V.rpm(); const bool sh = V.shiftT > 0, vm = V.s.vmax > 0 && V.vx > V.s.vmax; e.rpm = float(r); e.throttle = float(sa::sat(t)); e.shift = sh ? 1.f : 0.f; e.cut = V.limitT > 0 && r > V.s.red * .985 && t > .1 ? 1.f : 0.f;
	e.load = float(sh ? 0. : sa::sat(t) * V.tcCut * (vm ? .15 : 1.)); e.boost = V.s.turbo ? float(sa::sat(V.boost)) : 0.f; e.speed = float(std::abs(V.vx)); e.ramp = ramp; if (e.load < .06f && r < V.s.idle * 1.2) e.load = .05f; return e;   // 怠速有维持转速的小负荷
}
inline void useSpec(EngineSpec& s, const sa::Spec& v) { s.idle = float(v.idle); s.red = float(v.red); if (!v.turbo) s.turbos = 0; }
}
