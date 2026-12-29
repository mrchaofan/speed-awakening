// 资产流送。实测结论：显存堆与渲染池占八成，城市近处构件网格全部加起来不到 7 MB 且走廊里都在用，因此不逐格卸网格；
// 这里只管真正会闲置或越攒越多的东西：夜间车型、车库看过的车、换下来的实例组件。
#include "SAStream.h"
#include "SAGarage.h"
#include "Engine/AssetManager.h"
#include "DynamicResolutionState.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "HAL/IConsoleManager.h"
#include "Misc/App.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "AI/Navigation/NavCollisionBase.h"
#include "Camera/PlayerCameraManager.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "UObject/UObjectGlobals.h"
#include "UObject/UObjectIterator.h"

static TAutoConsoleVariable<int32> CVarBlack(TEXT("sa.OpenBlackFrames"), 60, TEXT("开场最多几帧先不画场景，用来压低显存峰值；分辨率降下来就提前结束。0 关闭"));

FSAStream& FSAStream::Get() { static FSAStream* S = new FSAStream; return *S; }

void FSAStream::Focus(const UWorld* W, const FVector& P) { Extra = P; ExtraAt = W->GetTimeSeconds(); Of = W; }

void FSAStream::Eyes(const UWorld* W, TArray<FVector, TInlineAllocator<4>>& Out) const
{
	const APlayerController* PC = W->GetFirstPlayerController(); if (PC && PC->PlayerCameraManager) Out.Add(PC->PlayerCameraManager->GetCameraLocation());
	if (const APawn* P = PC ? PC->GetPawn() : nullptr) { Out.Add(P->GetActorLocation()); Out.Add(P->GetActorLocation() + P->GetVelocity() * 2.f); }
	if (Of == W && W->GetTimeSeconds() - ExtraAt < 2) Out.Add(Extra);
}

TSharedPtr<FStreamableHandle> FSAStream::Load(TArray<FSoftObjectPath>&& P, TFunction<void()>&& Done)
{
	return UAssetManager::GetStreamableManager().RequestAsyncLoad(MoveTemp(P), FStreamableDelegate::CreateLambda([D = MoveTemp(Done)] { if (D) D(); }), FStreamableManager::DefaultAsyncLoadPriority, false);   // 不让管理器代持，句柄放掉就能回收
}

void FSAStream::Garage(int32 I)
{
	const TArray<FSACarSpec>& A = FSACarSpec::All(); TArray<TSharedPtr<FStreamableHandle>> Old = MoveTemp(Cars); Cars.Reset(); if (I < 0) { bAsk = true; return; }
	for (int32 D : { 1, -1 }) if (A.Num() > 2)
	{
		TArray<FSoftObjectPath> P; const FSACarSpec& S = A[(I + D + A.Num()) % A.Num()]; for (const FString& N : S.PartMeshes) P.Emplace(TEXT("/Game/Cars/Meshes/") + N + TEXT(".") + N);
		if (P.Num()) Cars.Add(Load(MoveTemp(P), nullptr));
	}
	Junk(60);
}

void FSAStream::Open()
{
	// 导航碰撞：每个带碰撞的网格都存一份，游戏不用引擎寻路。独立包由 DefaultDeviceProfiles.ini 在打包时剔除；编辑器里资产自带，摘掉引用，开场回收时释放
	int32 N = 0; for (TObjectIterator<UStaticMesh> I; I; ++I) if (I->GetNavCollision()) { I->SetNavCollision(nullptr); ++N; } UE_LOG(LogTemp, Display, TEXT("SA_STREAM 摘除导航碰撞 %d 份"), N);
	Shown = 0; Black = FApp::CanEverRender() && GEngine->GameViewport ? CVarBlack.GetValueOnGameThread() : 0; if (Black > 0) GEngine->GameViewport->bDisableWorldRendering = true;
}

/** 引擎的定时回收拉长到了 30 分钟（一次要停 0.1 秒以上），所以自己挑时机：开场热身刚结束、离开车库、或攒了很多且车停稳 */
void FSAStream::Tick(UWorld* W, float Dt)
{
	if (Black > 0)
	{
		FDynamicResolutionStateInfos I; GEngine->GetDynamicResolutionCurrentStateInfos(I); const bool bDyn = I.Status == EDynamicResolutionStatus::Enabled; ++Shown;
		if (--Black == 0 || (Shown > 12 && (!bDyn || I.ResolutionFractionUpperBounds[GDynamicPrimaryResolutionFraction] < .99f))) { Black = 0; if (GEngine->GameViewport) GEngine->GameViewport->bDisableWorldRendering = false; UE_LOG(LogTemp, Display, TEXT("SA_STREAM 第 %d 帧开始画场景"), Shown); }
	}
	const double T = W->GetTimeSeconds(); if (T < LastGc) { LastGc = 0; bOpened = false; }
	const APlayerController* PC = W->GetFirstPlayerController(); const APawn* P = PC ? PC->GetPawn() : nullptr; Still = P && P->GetVelocity().SizeSquared() < 30 * 30 ? Still + Dt : 0;
	const bool bOpen = !bOpened && T > 3; if (!bOpen && !(bAsk && Waste > 0) && !(Waste > 1500 && Still > 2 && !bHold && T - LastGc > 60)) { bAsk = false; return; }
	bOpened |= bOpen; bAsk = false; Waste = 0; LastGc = T; GEngine->ForceGarbageCollection(false);
}
