#pragma once
#include "CoreMinimal.h"

class ASAGameMode;

/** 最近安全位姿：四轮着地、未翻、在可停留的铺装面、车头朝行驶方向、车位空着时每 0.5 s 记一个，相邻至少 8 m，留最近 16 个。
 *  手动重置、落水、进入重置区都从最近的开始找，逐个重新贴地并查占用；短时间内连续重置就依次往更早的点退。 */
struct FSATrail
{
	struct FPose { FVector P; float Yaw; };
	static constexpr int32 Cap = 16; TArray<FPose, TInlineAllocator<Cap>> Q; float Clock = 0; double LastAt = -100;
	/** 平时每帧调用 */
	void Tick(const ASAGameMode& G, float Dt);
	/** 取一个可用位姿；全不可用返回 false。bAuto：由落水、重置区触发，不是玩家按键 */
	bool Take(const ASAGameMode& G, FTransform& Out, bool bAuto);
	/** 换车、瞬移后旧轨迹仍有效，无需清空 */ void Clear() { Q.Reset(); }
};

/** 验收：-SATrailTest=文件 在全图车道上取 30 个分散位置，沿车道开一段后用手动重置、落水、重置区三种方式触发 */
struct FSATrailTest { static bool Tick(ASAGameMode* G, float Dt); static bool Settle(ASAGameMode* G, float Dt); };
