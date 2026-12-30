#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAGhost.generated.h"

class ASACar; class ASACity; class ASAGameMode; class UCapsuleComponent; class UStaticMesh; class UStaticMeshComponent;

/** 夜里站在路中间的女鬼。极慢地朝玩家飘过来，转身也极慢；平时几乎不反光，只是一团黑影；走近瞬间恢复正常反光，远了又变回黑影；自己从不发光；始终是刚体。快速撞上后她就定在原地，不再伤车，但还挡着；慢速碰到不扣血，她照样走，走到车前停下。
 *  周围的灯：她在时闪烁 → 玩家看见她后熄灭 → 有车撞上她后变红，直到玩家离远、她消失 */
UCLASS()
class ASAGhost : public AActor
{
	GENERATED_BODY()
public:
	ASAGhost(); void Dress(UStaticMesh* M); void Show(float K); bool bLit = false, bStruck = false; void Sing(class USoundBase* S); void Hush(float Fade); UPROPERTY() TObjectPtr<class UAudioComponent> Song; float K = 0; float Came = 0;
	/** 车撞上她（玩家、车流、对手车、警车同一规则）：血量直接剩 1%，她仍是刚体。bMe 是否玩家。V0 撞前车速，J 引擎解算出的冲量：撞后车速 = V0 + J/m（游戏线程读到的车速是两个物理步之间的插值，不能用） */
	void Struck(class USAChassis& Ch, bool bMe, const FVector& V0, const FVector& J, const FHitResult& H);
	/** 只有一次杀伤力：不论哪辆车先撞上，撞过之后对所有车都不再扣血、不再损车，只剩刚体阻挡；Touch 是之后又碰到她的次数 */
	bool bSpent = false, bSeen = false; int32 Touch = 0; int32 NpcHits = 0; float NpcHp = 1; float Before = 0, After = 0, Slide = 0;   /* 沿接触面滑走的那部分车速 */
	static bool Slow(const FVector& V0);   // 车速低，碰到不算撞
	static constexpr float Left = .01f;
	UPROPERTY() TObjectPtr<UCapsuleComponent> Body; UPROPERTY() TObjectPtr<UStaticMeshComponent> Mesh;
};

/** 何时、在哪里出现。候选点在 Content/Data/ghost.txt（Scripts/make_ghost.py：远离人、店、灯、窗与岔口的路段）。
 *  只在夜晚的自由驾驶里出现，同时最多一个。走查：-SAAuto=0 -SANight -SAGhostTest。 */
UCLASS()
class USAGhosts : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Tick(float Dt) override; virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAGhosts, STATGROUP_Tickables); }
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
private:
	struct FSpot { FString Road; FVector P; float Yaw = 0, W = 0; }; struct FStep { FVector P; float S; };
	ASAGameMode* Game() const; bool Allowed() const; bool Ahead(const FVector& P, const FVector& F, float Len, TArray<FStep>& O) const; bool Pick(); bool Stand(const FSpot& S, FVector& Out) const; int32 Cars(const FVector& P, float R) const; void Drop(const TCHAR* Why, float Next); void Creep(float Dt); bool Sight() const; void Test(float Dt);
	TArray<FSpot> L; int32 At = -1, LastAt = -1; FVector Pos = FVector::ZeroVector, From = FVector::ZeroVector; float Cool = 0, Scan = 0, Gone = 0, Life = 0, MinD = 1e9f, Yaw = 0; bool bMet = false;
	UPROPERTY() TObjectPtr<ASAGhost> G; UPROPERTY() TObjectPtr<UStaticMesh> Model; UPROPERTY() TObjectPtr<class USoundBase> Tune; TSharedPtr<struct FStreamableHandle> LoadT; bool bNoTune = false; TSharedPtr<struct FStreamableHandle> Load; TWeakObjectPtr<ASACity> City;
};
