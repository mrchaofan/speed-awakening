#pragma once
#include "CoreMinimal.h"

/** 视角偏移：叠加在自动跟车镜头上的水平、俯仰角。只读视角输入，只写自己的两个角，不碰任何驾驶量。
 *  按住类（方向键、右摇杆）松开立即回正；移动类（鼠标、触控板单指移动与双指滑动）停 2 s 后回正。
 *  回正用固定时长的缓动，从当前角走到 0：不会过冲，走最短方向；任何视角输入立即打断。 */
struct FSALook
{
	static constexpr float BackTime = .5f, Idle = 2.f, KeyYaw = 150.f, KeyPitch = 70.f, MouseDeg = .10f, ScrollDeg = .16f;   // s, s, °/s, °/s, °/计数, °/点
	float Yaw = 0, Pitch = 0;   // 右、上为正
	void Reset() { *this = FSALook(); }
	/** Held：按住类，-1..1；Move：移动类，本帧转过的度数。YawMax ≥180 时可整圈转 */
	void Update(float Dt, const FVector2f& Held, const FVector2f& Move, float Sens, float YawMax, float Lo, float Hi);
private:
	enum class ESrc : uint8 { None, Held, Move } Src = ESrc::None; float Wait = 0, Back = -1, Y0 = 0, P0 = 0; FVector2f V = FVector2f::ZeroVector;
};

/** 双指滑动。Mac 上触控板滑动是 EGestureEvent::Scroll 手势：引擎的 PlayerController 不认这种手势，横向分量在进入按键系统前就丢了，
 *  所以在 Slate 预处理器里直接取横竖两个分量；没有手势信息的普通滚轮只有一个分量，当作俯仰（按住 Shift 为水平）。 */
namespace SALookIn
{
	void Hook(); void Unhook();
	/** 取走本帧累计的手指位移（右、上为正，单位：点）。bOn 为假时清空，滚动照旧交给界面 */
	FVector2f Take(bool bOn);
}
