#pragma once
#include "CoreMinimal.h"

/** 一次成绩：总用时、三段各自的累计时刻、奖牌（0 无 1 铜 2 银 3 金）。秒 */
struct FSABest { float T = 0, Sec[3] = {}; uint8 Medal = 0; };

/** 幽灵车轨迹：每 0.1 秒一帧，位置按厘米差分、姿态按 0.0055° 量化，约 13 字节一帧。时间基准是物理步 */
struct FSAGhost
{
	struct FKey { FVector P; FRotator R; float Steer; }; static constexpr float Step = .1f; static constexpr int32 MaxBytes = 100 * 1024;
	FString Car; float Time = 0; TArray<FKey> K; TArray<int32> Kit;
	bool At(float T, FTransform& X, float& Steer) const; void Pack(TArray<uint8>& Out) const; bool Unpack(const TArray<uint8>& In);
};

/** 玩家进度存档（Saved/Progress/progress.sav）：路线×车型的最佳成绩、已发现的停车点车辆、最后位置与时段、引导进度。
 *  带版本号与校验；先写临时文件再替换，旧的一份留作 .bak；主文件坏了用 .bak，都坏了从头开始并把坏文件另存为 .bad。
 *  自动测试不读写；-SASave=目录 可另指位置（测试用）。 */
class FSASave
{
public:
	static constexpr int32 Version = 1; static FSASave& Get();
	const FSABest* Best(int32 R, const FString& Car) const { return Bests.Find(Id(R, Car)); }
	/** 记下一次有效成绩；破纪录返回 true。奖牌只升不降 */
	bool Record(int32 R, const FString& Car, const FSABest& B);
	/** 该路线该档的幽灵车；没有或损坏时返回空 */
	TSharedPtr<FSAGhost> Ghost(int32 R, int32 Class) const; bool PutGhost(int32 R, int32 Class, const FSAGhost& G) const;
	bool Found(const FString& Car) const { return Seen.Contains(Car); } void Find(const FString& Car) { bool b; Seen.Add(Car, &b); if (!b) bDirty = true; } int32 NumFound() const { return Seen.Num(); }
	/** 玩法记录：测速、漂移区、飞跃、收集、对手赛、锦标赛等，键里不能有空格；没有记录为 0 */
	float Mark(const FString& K) const { const float* X = Marks.Find(K); return X ? *X : 0; } void SetMark(const FString& K, float V) { Marks.Add(K, V); bDirty = true; }
	struct FLast { bool bSet = false; FVector P = FVector::ZeroVector; float Yaw = 0; int32 Time = 0; FString Car; } Last;
	int32 Route = 1; uint32 Tips = 0; bool bDirty = false; FString State = TEXT("新存档");   // State：这次读取的结果，供自查与提示
	void Load(); bool Save(); static FString Dir(); static bool Off();
private:
	static FString Id(int32 R, const FString& C) { return FString::Printf(TEXT("%d %s"), R, *C); } bool Read(const FString& File, FString& Why); FString Text() const; TMap<FString, FSABest> Bests; TSet<FString> Seen; TMap<FString, float> Marks;
};
