#pragma once
#include "CoreMinimal.h"

/** 一条算好的路径。引擎坐标，厘米。算好后不再改动，界面与后台线程可同时读。 */
struct FSAPath
{
	enum ETurn : uint8 { Straight, Right, Left, KeepRight, KeepLeft, SharpRight, SharpLeft, UTurn, Arrive };
	struct FTurn { float S; ETurn Kind; FString Name; };   // 里程、动作、进入的路名（同名时为空）
	TArray<FVector> P; TArray<float> S; TArray<int16> Road; TArray<FTurn> Turns; FVector Goal = FVector::ZeroVector; float Length = 0, StartGap = 0; double Ms = 0; bool bUTurn = false;
	FVector At(float X, int32* Seg = nullptr) const; static const TCHAR* Name(ETurn K);
};

/** 行车线图（Content/Data/roadnet.bin，由 stage3/scripts/make_map.py 生成）。
 *  每个状态点属于一条有方向的车道，标高取自真实路面；上下层只经由真实匝道或路口连线相通，因此算路不会跳层，也不会逆行。只读，可在任意线程使用。 */
struct FSANet
{
	struct FRoad { FString Name; bool bOne, bLoop; }; struct FLane { int32 Road, First, Num; bool bLoop; }; struct FLink { int32 A, B; float Len, Cost; int32 Kind, G0, GN; };
	TArray<FRoad> Roads; TArray<FLane> Lanes; TArray<FLink> Links; TArray<FVector3f> P, Geo; TArray<float> W; TArray<uint8> Fl; TArray<int16> LaneOf; TArray<int32> Out;   // Out：按起点排好序的连线在 Links 里的起始下标
	bool Load(); int32 Num() const { return P.Num(); } SIZE_T Bytes() const;
	int32 Next(int32 I) const { const FLane& L = Lanes[LaneOf[I]]; const int32 K = I - L.First + 1; return K < L.Num ? I + 1 : L.bLoop ? L.First : -1; }
	int32 Prev(int32 I) const { const FLane& L = Lanes[LaneOf[I]]; return I > L.First ? I - 1 : L.bLoop ? L.First + L.Num - 1 : -1; }
	FVector2f Dir(int32 I) const { const int32 A = Prev(I), B = Next(I); return (FVector2f(P[B < 0 ? I : B]) - FVector2f(P[A < 0 ? I : A])).GetSafeNormal(); }
	/** C 附近每条车道上最近的一个可达状态点；只取离最近那条不超过 Band 的。Lay 为允许的高差，≤0 表示不看高度 */
	struct FNear { int32 I; float D; }; void Near(const FVector& C, float Band, float Lay, TArray<FNear>& O) const;
	/** 大地图选点：平面上离得最近的路；上下层重叠时取看得见的上层。返回状态点，R 厘米内没有路则 -1 */
	int32 Pick(const FVector2D& C, float R) const;
	/** 从 From（车头朝向 Yaw）到 To 的最短可行路径；找不到返回空 */
	TSharedPtr<FSAPath> Find(const FVector& From, float Yaw, const FVector& To) const;
private:
	void Guide(FSAPath& X, const TArray<TPair<int32, FIntPoint>>& Used) const;
};
