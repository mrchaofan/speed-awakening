#pragma once
#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "SAWorldBuilder.h"
#include "SATrail.h"
#include "SAGameMode.generated.h"

class ASACar;

/** 旗舰路线计时 + 自动测试驾驶员（-SAAuto=圈数 -SAPace=0.85 -SAShots）。 */
UCLASS()
class ASAGameMode : public AGameModeBase
{
	GENERATED_BODY()
public:
	ASAGameMode();
	virtual void BeginPlay() override;
	virtual void Tick(float Dt) override;

	UPROPERTY() TObjectPtr<ASACar> Car;
	FSARoute Route;
	int32 Idx = 0, Lap = 0, NextCP = 0; double LapStart = -1, Now = 0; float LastLap = 0, BestLap = 0;
	TArray<float> Sec, BestSec; float SecDelta = 0; bool bLapDirty = false;
	float Stuck = 0; int32 WarmAt = 0;   // ≥0 表示正在预热
	/** 重置到最近的安全位姿（SATrail.h），没有可用的才回路线点；贴地静止。菜单与 Backspace 共用。bAuto：落水、重置区触发 */
	void ResetCar(bool bAuto = false); void OpenGarage() { SetGarage(true); } void CloseGarage() { SetGarage(false); } void SetGarage(bool bOn);
	int32 ResetCount() const { return Resets; } friend class USAMap; FString Note; double NoteT = -100; bool bPlaced = false; int32 Safe = 0;
	void SetNight(bool bOn); bool bNight = false; int32 TimeMode = 0;
	/** 片头播放中（SAAttract.cpp）：不计时，不接受驾驶与视角输入 */
	bool bAttract = false;
private:
	bool CarShots(); bool DriveTest(float Dt); bool GuardTest(float Dt); void Garage(); int32 GarRow = 0; friend class ASAHUD; friend class USASpots; friend class USARace; friend struct FSARaceTest;
	void StartLap(); void Drive(float Dt); void Finish(const FString& Why); bool Spot(int32 I, FTransform& T) const; bool Place(int32 I); bool Water(const FVector& P) const; void Hazard(float Dt); bool Checks(float Dt); void Press(float K, bool Th, bool Br); float WaterT = 0, VoidT = 0, ZoneT = 0, DeadT = 0; void Death(float Dt); double ZoneAt = -100; friend struct FSAZoneTest; friend class USAStreet; friend struct FSATrail; friend struct FSATrailTest; FSATrail Trail; bool Vacant(const FTransform& T, float Gap) const; bool bOldReset = false; mutable TWeakObjectPtr<class UPrimitiveComponent> Ground, Sea; float WantS = 0, WantT = 0, WantB = 0, AccT = 0, AccB = 0; bool bT = false, bB = false; void Shots(); bool Cams(); bool WarmUp(); TArray<TArray<float>> CamList; int32 CamAt = -1, CamF = 0; UPROPERTY() TObjectPtr<class ACameraActor> CamA; double CamT = 0; TArray<float> Ft;
	int32 AutoLaps = 0; float Pace = .85f; FString Csv; double AutoT = 0; float KeyClock = 0; bool bShots = false, bRealKeys = false, bInputSeen = false, bHeld[4] = {}; int32 ShotAt = 0; int32 Resets = 0;
	int32 AirFrames = 0, Frames = 0, Off = 0, KeyFlips = 0; float ScrapeT = 0, MaxAir = 0, Air = 0, MaxLat = 0, MaxKmh = 0, PrevKey = 0;
};

UCLASS()
class ASAHUD : public AHUD { GENERATED_BODY() public: virtual void DrawHUD() override; };
