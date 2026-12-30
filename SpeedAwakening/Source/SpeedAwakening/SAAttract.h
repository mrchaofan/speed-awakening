#pragma once
#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAAttract.generated.h"

class SSATitle;

/** 片头机位。世界机位：A→B 为相机位移，La→Lb 为注视点（局部米制，z 向上）。车特写：A/B 为（方位角°，距离 m，高 m），注视点为车身坐标 */
struct FSAShot { FString Name; FVector A, B, La, Lb; float Fov = 50, Dur = 10; bool bCar = false; float Train = -1; /* ≥0：开拍后多少秒列车进站停稳 */ float Bias = 0; };

/** 片头：场景预热好之后显示片名与“按任意键开始”，循环播放精选机位，昼夜约 68 s 一圈；按键后短暂黑场切到车后。
 *  自成一体，只通过 ASAGameMode::bAttract、ASACar::bViewLock 与外界联系。任何自查参数下不出现。
 *  调试：-SAAttract 强制开启；-SAAttractShots=目录 每机位晨昼昏夜截图；-SAAttractLapse=目录 固定机位拍一整圈昼夜；-SAAttractRun=秒 统计卡顿后退出；-SAAttractTest 注入按键走查；-SAAttractCams=文件 替换机位表 */
UCLASS()
class USAAttract : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override;
	virtual void Tick(float Dt) override; virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAAttract, STATGROUP_Tickables); }
	/** 从驾驶返回片头：先黑场，再把车放回最后安全位置 */
	void Back();
	/** 输入预处理：返回 true 表示被片头吃掉。进入片头所按的键要松开后再按才会传给游戏 */
	bool OnDown(const FKey& K, bool bRepeat, bool bCombo); bool OnUp(const FKey& K) { return Held.Remove(K) > 0; } bool OnAnalog(const FKey& K, float V);

	enum class EState : uint8 { Off, Load, Show, Out, Dark, In, Leave, Rise }; EState State = EState::Off;
	float Veil = 1, Prog = 0, T = 0, ShowT = 0; int32 At = 0, PsoSt = 0, PsoMax = 0; double PsoT = 0; TArray<FSAShot> List; UPROPERTY() TObjectPtr<class UFont> Font; bool MenuOpen() const;
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type Ty) const override { return Ty == EWorldType::Game; }
private:
	class ASAGameMode* Game() const; class ASACity* City() const; APlayerController* Player() const;
	void Begin(); void End(); void LoadList(); void View(int32 I, float U, FVector& P, FRotator& R) const; void Put(int32 I, float U, bool bCut); void Aim(int32 I); void Next(); void Clock(float Dt); void Lamps(); void ShowHud(bool b); bool Blocked(const FVector& P) const;
	void Warm(float Dt); bool Capture(); bool Lapse(); void Stat(); void Test(float Dt);
	TSharedPtr<SSATitle> Ui; TSharedPtr<class IInputProcessor> In; TSet<FKey> Held, AnaHeld; UPROPERTY() TObjectPtr<class ACameraActor> Cam; FTransform Park; float Hour = 16.6f, LampK = -1; int32 WarmN = 0, WarmF = 0, Fr = 0, Bad = 0, Step = 0; double T0 = 0, Last = 0, StepT = 0, RunT = 0; int32 Aimed = -1; bool bCutEarly = false; FString ShotDir, LapseDir; float RunFor = 0; bool bTest = false; TArray<float> Ft; int32 Hitch = 0, HitchLit = 0, Calm = 0; float Dark = 0; double Real = 0; bool Settled();
};
