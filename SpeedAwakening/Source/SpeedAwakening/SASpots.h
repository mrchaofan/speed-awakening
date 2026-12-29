#pragma once
#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "GameFramework/Actor.h"
#include "SACar.h"
#include "SASpots.generated.h"

class ASACity; class ASATraffic; class ASAGameMode; class USACarBody; class UInstancedStaticMeshComponent; struct FStreamableHandle;

/** 停车点换车（用户决定第 79 条）。点位读 Content/Data/spots.txt（米、z 向上、yaw 逆时针）；本接口对外一律是引擎坐标：厘米、y 已取反、Yaw 为引擎角度。 */
struct FSpot { FString Car, Name; FVector P = FVector::ZeroVector; float Yaw = 0; bool bPresent = false; };

/** 停着的一辆车的画面：远处用整车合并网格，靠近后换成零件化车身。只管显示，碰撞由 ASATraffic 刚体负责。 */
UCLASS()
class ASASpotCar : public AActor
{
	GENERATED_BODY()
public:
	ASASpotCar(); UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> Far; UPROPERTY() TObjectPtr<USACarBody> Near; UPROPERTY() TArray<TObjectPtr<class UMaterialInstanceDynamic>> Mids; bool bNear = false; int32 Shown = 0;
	void Init(const FSACarState& S); void Build(const FSACarState& S); void Drop(); void Pose(const float* Comp, const float* Spin, float Steer); void Dent(const TArray<FSADent>& D);
};

/** 停车点、玩家旧车、换乘。自动走查：-SASpotTest；拍照：-SASpotShots。 */
UCLASS()
class USASpots : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	/** 15 个停车点，顺序固定。bPresent：该点此刻停着可换乘的车 */
	const TArray<FSpot>& List() const { return Spots; }
	/** 玩家留在路上的旧车：位置（引擎坐标）与车型 id */
	void Leftover(TArray<FVector>& P, TArray<FString>& Car) const;
	/** 换乘键：只有正显示提示时才有效 */ void Press();
	/** 正在提示的车名；空表示没有提示 */ FString Prompt() const;
	/** 撞毁重生：选离 P 最近、放得下车的停车点并提前载入那辆车；Go 把玩家换成那辆车放到该点。没有可用的点返回 false */
	bool Pick(const FVector& P); bool Go(FString& Name);
	/** C 附近没有换成刚体的停放车与旧车：位姿、半长半宽（厘米）。避让、相机、障碍检查用 */
	void Bodies(const FVector& C, float R, TFunctionRef<void(const FTransform&, const FVector2D&)> F) const;

	virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override; virtual void Tick(float Dt) override; virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USASpots, STATGROUP_Tickables); }
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game || T == EWorldType::PIE; }
private:
	struct FHeld { FSACarState S; FTransform T; int32 Spot = -1; bool bSet = false, bHurt = false; TWeakObjectPtr<ASASpotCar> A; TWeakObjectPtr<ASATraffic> Rig; TSharedPtr<FStreamableHandle> H; float Rest = 0, Gone = 0; uint32 Id = 0; };
	TArray<FSpot> Spots; TArray<FHeld> Held; TArray<uint8> Marked; UPROPERTY() TArray<TObjectPtr<ASATraffic>> Pool; TWeakObjectPtr<ASACity> City; uint32 NextId = 1, Aim = 0; float Still = 0, Clock = 0, Fade = -1; int32 Swaps = 0, Popped = 0, Dest = -1; TSharedPtr<FStreamableHandle> DestH; bool Bay(int32 I, FHeld& Out);
	ASAGameMode* Game() const; ASACar* Me() const; bool Seen(const FVector& P) const; bool Settle(FHeld& H) const; bool Room(const FHeld& H) const; void Fresh(int32 I); void Kill(int32 I); void Look(FHeld& H, const FVector& P); void Wake(FHeld& H); void Rest(FHeld& H); void Contact(float Dt); void Keep(float Dt); void Mark(int32 I); void Choose(float Dt); void Swap(); FHeld* Find(uint32 Id) { return Held.FindByPredicate([&](const FHeld& X) { return X.Id == Id; }); } const FHeld* Find(uint32 Id) const { return Held.FindByPredicate([&](const FHeld& X) { return X.Id == Id; }); }
	static FVector2D Half(const FString& Id); static float Gap(const FTransform& A, const FVector2D& D, const FTransform& B, const FVector2D& E); friend struct FSpotTest; friend class USAMap;
	bool PlaceAt(int32 I) const; bool Test(float Dt); bool Shots(float Dt);   // 走查与拍照在 SASpotsTest.cpp
};
