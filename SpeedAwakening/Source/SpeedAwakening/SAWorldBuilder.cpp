#include "SAWorldBuilder.h"
#include "ProceduralMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "UObject/ConstructorHelpers.h"

static FString DataPath(const FString& N) { return FPaths::ProjectContentDir() / TEXT("Data") / N; }

bool FSARoute::Load(const FString& Name)
{
	TArray<uint8> B;
	if (!FFileHelper::LoadFileToArray(B, *DataPath(Name)) || B.Num() < 8 || FMemory::Memcmp(B.GetData(), "SAR1", 4) != 0) return false;
	const int32 N = *reinterpret_cast<const int32*>(B.GetData() + 4);
	if (N < 8 || B.Num() != 8 + N * 20) return false;
	const float* F = reinterpret_cast<const float*>(B.GetData() + 8);
	for (int32 I = 0; I < N; ++I, F += 5) { Pos.Add(FVector(F[0], F[1], F[2])); Width.Add(F[3]); Speed.Add(F[4] / 100.f); }
	for (int32 I = 0; I < N; ++I) { S.Add(Length); Length += FVector::Dist(Pos[I], Pos[(I + 1) % N]); }
	return true;
}

int32 FSARoute::Nearest(const FVector& P, int32 Hint, int32 Window) const
{
	int32 Best = 0; double D = TNumericLimits<double>::Max(); const int32 N = Num();
	const int32 A = Hint < 0 ? 0 : Hint - Window, E = Hint < 0 ? N - 1 : Hint + Window;
	for (int32 K = A; K <= E; ++K)
	{
		const int32 I = ((K % N) + N) % N; const FVector V = P - Pos[I];
		const double Q = V.X * V.X + V.Y * V.Y + 4.0 * V.Z * V.Z;     // 叠层处高度权重更大，避免跳层
		if (Q < D) { D = Q; Best = I; }
	}
	return Best;
}

ASAWorldBuilder::ASAWorldBuilder()
{
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	RootComponent->SetMobility(EComponentMobility::Static);
#if WITH_EDITOR   // 灰盒材质不进包
	static ConstructorHelpers::FObjectFinderOptional<UMaterialInterface> M(TEXT("/Game/Greybox/M_Greybox.M_Greybox"));
	BaseMaterial = M.Succeeded() ? M.Get() : nullptr;
#endif
}
void ASAWorldBuilder::OnConstruction(const FTransform& T) { Super::OnConstruction(T); if (Built.Num() == 0) Rebuild(); }
void ASAWorldBuilder::BeginPlay() { Super::BeginPlay(); if (Built.Num() == 0) Rebuild(); }

/** 夜间自发光：标线、护栏、建筑网格线；路面、地形、江面不发光。 */
void ASAWorldBuilder::SetGlow(float V)
{
	const float G[] = { 0, .5f, .25f, 0, 0, 0, .9f, 0, .9f };
	for (int32 I = 0; I < Mids.Num() && I < UE_ARRAY_COUNT(G); ++I) if (Mids[I]) Mids[I]->SetScalarParameterValue(TEXT("Glow"), V * G[I]);
}

void ASAWorldBuilder::Rebuild()
{
	Mids.Reset();
	for (UActorComponent* C : Built) if (C) C->DestroyComponent();
	Built.Reset();
	TArray<uint8> B;
	if (!FFileHelper::LoadFileToArray(B, *DataPath(TEXT("world.bin"))) || B.Num() < 12 || FMemory::Memcmp(B.GetData(), "SAW1", 4) != 0)
	{
		UE_LOG(LogTemp, Error, TEXT("SA: 缺少 Content/Data/world.bin，请先运行 stage1/scripts/gen_world.py")); return;
	}
	const uint8* P = B.GetData() + 4;
	auto Int = [&P] { const int32 V = *reinterpret_cast<const int32*>(P); P += 4; return V; };
	auto Mat = [this](FLinearColor C, float Grid) -> UMaterialInterface*
	{
		if (!BaseMaterial) return nullptr;
		UMaterialInstanceDynamic* D = UMaterialInstanceDynamic::Create(BaseMaterial, this);
		D->SetVectorParameterValue(TEXT("Color"), C); D->SetScalarParameterValue(TEXT("Grid"), Grid); Mids.Add(D); return D;
	};
	// 路面 / 标线 / 护栏 / 混凝土 / 地形 / 江面
	UMaterialInterface* Mats[] = { Mat({.055f,.058f,.065f}, 0), Mat({.85f,.85f,.8f}, 0), Mat({.75f,.32f,.08f}, 0), Mat({.33f,.33f,.32f}, 0), Mat({.17f,.21f,.15f}, 1), Mat({.05f,.13f,.15f}, 0) };
	const int32 NSec = Int(), NBox = Int(); int32 Tris = 0;
	for (int32 K = 0; K < NSec; ++K)
	{
		const int32 M = Int(); const bool bCol = Int() != 0; const int32 NV = Int(), NT = Int();
		TArray<FVector> V, Nm; V.SetNumUninitialized(NV); Nm.SetNumUninitialized(NV);
		const float* F = reinterpret_cast<const float*>(P);
		for (int32 I = 0; I < NV; ++I) V[I] = FVector(F[I * 3], F[I * 3 + 1], F[I * 3 + 2]);
		F += NV * 3;
		for (int32 I = 0; I < NV; ++I) Nm[I] = FVector(F[I * 3], F[I * 3 + 1], F[I * 3 + 2]);
		P += NV * 24;
		TArray<int32> T(reinterpret_cast<const int32*>(P), NT * 3); P += NT * 12; Tris += NT;
		UProceduralMeshComponent* C = NewObject<UProceduralMeshComponent>(this, NAME_None, RF_Transient);
		C->bUseComplexAsSimpleCollision = true; C->bUseAsyncCooking = false;
		C->SetupAttachment(RootComponent); C->SetMobility(EComponentMobility::Static); C->RegisterComponent();
		C->SetCollisionProfileName(bCol ? TEXT("BlockAll") : TEXT("NoCollision"));
		C->CreateMeshSection(0, V, T, Nm, {}, {}, {}, bCol);
		if (UMaterialInterface* X = Mats[FMath::Clamp(M, 0, 5)]) C->SetMaterial(0, X);
		Built.Add(C);
	}
	UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
	UInstancedStaticMeshComponent* I3[3];
	const FLinearColor Col[3] = { {.42f,.42f,.43f}, {.33f,.33f,.32f}, {.72f,.68f,.60f} };
	for (int32 K = 0; K < 3; ++K)
	{
		I3[K] = NewObject<UInstancedStaticMeshComponent>(this, NAME_None, RF_Transient);
		I3[K]->SetStaticMesh(Cube); I3[K]->SetupAttachment(RootComponent); I3[K]->SetMobility(EComponentMobility::Static);
		I3[K]->SetCollisionProfileName(TEXT("BlockAll")); I3[K]->RegisterComponent();
		if (UMaterialInterface* X = Mat(Col[K], K == 1 ? 0.f : 1.f)) I3[K]->SetMaterial(0, X);
		Built.Add(I3[K]);
	}
	const float* F = reinterpret_cast<const float*>(P);
	for (int32 K = 0; K < NBox; ++K, F += 8)
		I3[FMath::Clamp(int32(F[7]), 0, 2)]->AddInstance(FTransform(FRotator(0, F[6], 0), FVector(F[0], F[1], F[2]), FVector(F[3], F[4], F[5]) * 2.0));   // 引擎立方体边长 1m
	UE_LOG(LogTemp, Display, TEXT("SA: 灰盒构建完成，网格 %d 段 %d 三角形，体块 %d"), NSec, Tris, NBox);
}
