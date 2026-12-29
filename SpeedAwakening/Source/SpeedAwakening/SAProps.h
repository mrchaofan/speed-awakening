#pragma once
#include "CoreMinimal.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "SAProps.generated.h"

class UBodySetup; class UStaticMesh; class UInstancedStaticMeshComponent; class UProceduralMeshComponent; class USAChassis;

/** 街具的一个单件：凸包取自模型本身（props.bin），厘米、街具坐标。 */
struct FSAPiece { FString Mesh; float Mass = 1; FVector Off = FVector::ZeroVector; TArray<TArray<FVector>> H; FBox Box{ ForceInit }; TArray<FBox> HB; };
/** Kind 0 自由摆放，1 锚固、能量超过 Break（焦耳）时断开，2 撞不动 */
struct FSAPropSpec { int32 Kind = 0; float Break = 0; TArray<FSAPiece> P; FBox Box{ ForceInit }; static const TMap<FString, FSAPropSpec>& All(); };

UCLASS()
class USAPropBody : public UPrimitiveComponent
{
	GENERATED_BODY()
public:
	USAPropBody(); virtual UBodySetup* GetBodySetup() override { return Body; } virtual FBoxSphereBounds CalcBounds(const FTransform& T) const override { return FBoxSphereBounds(Box.IsValid ? Box : FBox(FVector(-50), FVector(50))).TransformBy(T); }
	UPROPERTY() TObjectPtr<UBodySetup> Body; FBox Box{ ForceInit };
	static UBodySetup* Make(UWorld* W, UObject* Outer, const TArray<TArray<FVector>>& H);
};

/** 街具或护栏断段的刚体，由 ASACity 统一取用和回收。没被撞之前只有碰撞、不显示，画面仍是原来的实例。 */
UCLASS()
class ASAProp : public AActor
{
	GENERATED_BODY()
public:
	ASAProp(); virtual void BeginPlay() override;
	/** Dynamic=false 时为静止障碍 */
	void Wake(const FSAPiece& P, const FTransform& T, bool bDynamic); void WakeHull(const TArray<TArray<FVector>>& H, const FBox& B, const FTransform& T, float Mass);
	void SetDynamic(bool b); void Show(UStaticMesh* M, const TArray<float>& Data, const FVector& Sign); void Free(); void Sleep();
	UPROPERTY() TObjectPtr<USAPropBody> Body; UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> Mesh; UPROPERTY() TObjectPtr<UProceduralMeshComponent> Pm;
	bool bLive = false, bDyn = false, bFree = false, bHit = false; FVector Vel = FVector::ZeroVector; bool bMover = false;   /* 按路线开的大车：不受力，但有速度有重量 */ float Mass = 1, Break = 0; TWeakObjectPtr<USAChassis> By;
private:
	UFUNCTION() void OnHit(UPrimitiveComponent* A, AActor* O, UPrimitiveComponent* C, FVector N, const FHitResult& H); void Start(const FTransform& T, float M, bool bDynamic);
};
