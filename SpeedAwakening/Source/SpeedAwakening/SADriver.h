#pragma once
#include "CoreMinimal.h"
#include "SAWorldBuilder.h"

class ASACar;

/** 对手车与警车的驾驶员。只写虚拟按键（KeySteer、KeyThrottle、KeyBrake），之后走与玩家相同的输入层、动力学和碰撞，没有任何额外的力或抓地。
 *  Race 沿闭合路线跑；Chase 沿玩家留下的轨迹追。做法取自测试驾驶员 ASAGameMode::Drive，这里每辆车各有一份状态。 */
struct FSADriver
{
	struct FNear { FVector P, V; };
	/** Pace 为配速（1 = 测试驾驶员的极限）；Bias 为偏离路线中线的习惯位置，米 */
	void Begin(const FSARoute* Rt, int32 At, float Pc, float Bs) { R = Rt; Idx = At; Pace = Pc; Bias = Bs; Lim.Reset(); Clock = 0; Side = Bs; }
	void Race(ASACar& C, float Dt, const TArray<FNear>& Near);
	/** Aim 为要去的点，Want 为想要的车速 m/s */
	void Toward(ASACar& C, const FVector& Aim, float Want);
	const FSARoute* R = nullptr; int32 Idx = 0; float Pace = .85f, Bias = 0;
	/** 路面实测的坡度突变限速（m/s），每条路线只算一次 */
	static const TArray<float>& Rough(const FSARoute& Rt, const UWorld* W);
private:
	TArray<float> Lim; float Clock = 0, Side = 0;
};
