#pragma once
#include "CoreMinimal.h"
#include "SAWorldBuilder.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAStreet.generated.h"

class ASACar; class ASAGameMode; class UCanvas; class UFont; class UProceduralMeshComponent; class UMaterialInstanceDynamic;

/** 漂移计分：角度 × 车速 × 倍率。漫游、漂移区和漂移赛共用。撞到东西当前这一段作废，已入账的不受影响 */
struct FSADriftScore
{
	float Live = 0, Total = 0, Best = 0, Idle = 0, T = 0, Mult = 1, Angle = 0; int32 Hits = 0; bool bLost = false; double EndT = -100; float Shown = 0;
	/** 返回这一帧入账的分 */
	float Tick(const ASACar& C, float Dt); void Reset() { *this = FSADriftScore(); }
};

/** 街头玩法点。数据在 Content/Data/acts.txt（Scripts/make_acts.py） */
struct FSAAct { enum EKind : uint8 { Trap, Drift, Jump, Item } Kind; FString Name; FVector P, D, R; float W = 0, Goal = 0; int32 Route = 0, A = 0, B = 0; };

/** 自由驾驶的玩法：测速点、漂移区、飞跃点、收集灯笼、警车追逐，以及漂移计分。只在有比赛层时创建；比赛中只保留漂移计分。
 *  走查：-SAStreetTest。 */
UCLASS()
class USAStreet : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	static USAStreet* Of(const UObject* W); const TArray<FSAAct>& Acts() const { return L; } static FString Key(const FSAAct& A);
	FSADriftScore Drift; int32 NumItems() const; int32 GotItems() const; void Hud(UCanvas* C, UFont* F, float U);
	/** 警车 */
	enum class EChase : uint8 { None, Coming, On, Away }; EChase Chase = EChase::None; float Heat = 0, Evade = 0, Hold = 0, ChaseT = 0; const TArray<TWeakObjectPtr<ASACar>>& Cops() const { return Cop; }
	void Call(int32 N, const TCHAR* Why); void EndChase(bool bSay); bool Siren(const FVector& Ear, FVector& P, FVector& V) const;

	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Tick(float Dt) override; virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAStreet, STATGROUP_Tickables); }
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
private:
	void Free(float Dt); void Show(float Dt); void Police(float Dt); void Test(float Dt); void Pics(float Dt); void Say(const FString& A, const FString& B, const FLinearColor& C); bool Spawn(int32 I); ASAGameMode* Game() const; int32 Star(const FSAAct& A, float V) const;
	TArray<FSAAct> L; UPROPERTY() TArray<TObjectPtr<UProceduralMeshComponent>> Pm; UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> Mi; UPROPERTY() TObjectPtr<AActor> Holder; FVector Last = FVector::ZeroVector; bool bLast = false; float Spin = 0, ScanT = 0;
	int32 Zone = -1, ZoneI = 0; float ZoneS = 0, ZoneT = 0; int32 Jp = -1; bool bAir = false; FVector JA; float AirT = 0, JumpV = 0, JumpArm = 0;
	struct FCop { int32 Ti = 0; float Clock = 0, Stuck = 0, Far = 0, Push = 0, Back = 0; /* 顶住多久了；还要退开多久 */ UProceduralMeshComponent* Bar[2] = {}; UMaterialInstanceDynamic* Bm[2] = {}; class UPointLightComponent* Pl = nullptr; }; TArray<TWeakObjectPtr<ASACar>> Cop; TArray<FCop> Cs; struct FCrumb { FVector P; float V; }; TArray<FCrumb> Tr; int32 Tr0 = 0; int32 Want = 0, Hits0 = 0; float Coming = 0, Flash = 0, CoolT = 0, WheelsUp = 0;
	FString M1, M2; FLinearColor Mc; double MsgT = -100;
};
