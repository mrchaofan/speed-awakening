#pragma once
#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAMusic.generated.h"

/** 片头配乐：片头出现时淡入循环，离开片头时低通扫频加淡出，收在拍点上；驾驶时停止并释放。
 *  自成一体：每帧读 ASAGameMode::bAttract 与 FSASettings 的 VolMusic、VolMaster（编译期探测，成员还不存在时视为 false 与 1）。
 *  全程只有一个音频组件和一个 0–1 的进程量 U；音量与截止频率都是 U 的连续函数，反复进出只是让 U 调头，不会叠放，也不会跳变。
 *  调试：-SAMusicStyle=0|1|2；-SAMusicTest 自动走查并把主输出录成 wav（ue.sh musictest：-DeterministicAudio 离线渲染，不经过声卡；不能加 -benchmark，那会关掉音频） */
UCLASS()
class USAMusic : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override; virtual void Tick(float Dt) override;
	virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAMusic, STATGROUP_Tickables); }
	float U = 0;   // 0 无声 1 全开
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type Ty) const override { return Ty == EWorldType::Game; }
private:
	bool Want() const; bool Focus() const; float Vol() const; void Load(); void Start(); void Stop(); void Test(float Dt);
	UPROPERTY() TObjectPtr<class USoundBase> Wave; UPROPERTY() TObjectPtr<class UAudioComponent> Comp;
	bool bLoading = false, bFail = false, bOut = false, bTest = false, tWant = false, tFocus = true; float OutT = 2, Foc = 1, V = 1, Beat = .577f, At = 0, tVol = 1; double PlayT = 0; int32 Style = 0, Starts = 0, Step = -1, Most = 0, Bad = 0; double T = 0; uint64 Mem0 = 0;
};
