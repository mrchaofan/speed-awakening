#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "SAWorldBuilder.generated.h"

struct FSARoute
{
	TArray<FVector> Pos; TArray<float> Width, Speed, S; float Length = 0.f;   // 厘米；Speed 为 m/s 理想速度
	bool Load(const FString& Name);
	int32 Num() const { return Pos.Num(); }
	int32 Nearest(const FVector& P, int32 Hint = -1, int32 Window = 40) const;
	FVector Dir(int32 I) const { const int32 N = Num(); return (Pos[(I + 1) % N] - Pos[(I + N - 1) % N]).GetSafeNormal(); }
	float Lateral(int32 I, const FVector& P) const { return FVector::DotProduct(P - Pos[I], FVector::CrossProduct(FVector::UpVector, Dir(I)).GetSafeNormal()); }
	int32 Ahead(int32 I, float Cm) const { return (I + FMath::RoundToInt(Cm * Num() / Length)) % Num(); }
};

/** 从 Content/Data/world.bin（stage1/scripts/gen_world.py 生成）构建灰盒：路面、护栏、地形、建筑体块、轻轨。 */
UCLASS()
class ASAWorldBuilder : public AActor
{
	GENERATED_BODY()
public:
	ASAWorldBuilder();
	UPROPERTY(EditAnywhere, Category = "灰盒") TObjectPtr<UMaterialInterface> BaseMaterial;
	UFUNCTION(CallInEditor, Category = "灰盒") void Rebuild();
	void SetGlow(float V);
	virtual void OnConstruction(const FTransform& T) override;
	virtual void BeginPlay() override;
private:
	UPROPERTY(Transient) TArray<TObjectPtr<UActorComponent>> Built;
	UPROPERTY(Transient) TArray<TObjectPtr<class UMaterialInstanceDynamic>> Mids;
};
