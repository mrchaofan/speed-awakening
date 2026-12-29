#pragma once
#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAViewTest.generated.h"

/** 视角自查。全部经 FSlateApplication 发按键、鼠标、手势、摇杆事件，和硬件事件走同一条路；角度从相机管理器的实际朝向量。
 *  -SAViewTest：按时间线逐项检查，输出 SA_VIEW，结束自行退出。
 *  -SACamLook：在任何自动运行（-SACamTest、-SAAuto=1）里不停地转视角并复核机位，结束时输出 SA_VIEW cam。
 *  -SAViewShot：车外各方向与全部车型车头视角的限位处截图，存 Saved/Shots/look_*.png。 */
UCLASS()
class USAViewTest : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void Tick(float Dt) override; virtual void Deinitialize() override; virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAViewTest, STATGROUP_Tickables); }
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type Wt) const override { return Wt == EWorldType::Game; }
private:
	struct FStep { FString Name; float Dur; TFunction<void()> In; TFunction<void(float)> Each; TFunction<void()> Out; };
	void Build(); void Stir(float Dt); void Shots(); void Ck(const FString& N, bool b); void Key(const FKey& K, bool bDown); void Tap(const FKey& K); void Stick(float X, float Y); void SendStick(); void Mouse(int32 X, int32 Y); void Swipe(float X, float Y, bool bNat = true);
	class ASAGameMode* G = nullptr; class ASACar* Car = nullptr; class APlayerController* PC = nullptr; TArray<FStep> Q; int32 At = -1, Bad = 0, Num = 0; float T = 0, Yaw = 0, Pit = 0, Base = 0; FTransform X0;
	// 量测：YOff 松手时角度，Tb 开始回正的时刻，Te 回到 0 的时刻，Ov 过冲，bMono 是否单调
	float YOff = 0, Tb = -1, Te = -1, Ov = 0, Prev = 0, A = 0, B = 0; bool bMono = true, bRaw = false; float StX = 0, StY = 0, StX0 = 0, StY0 = 0; int32 Dif = 0, LastK = -1; int32 Fr = 0, Off = 0, Hud = 0; float MaxY = 0, StirT = 0; FRandomStream Rn{ 11 }; TArray<float> Hist; FVector End = FVector::ZeroVector; int32 Mdl = 0; TArray<int32> Kit0;
	void Watch0() { YOff = Yaw; Tb = Te = -1; Ov = 0; Prev = Yaw; bMono = true; } void Watch(float Sec); void Report(const TCHAR* N, float Delay);
};
