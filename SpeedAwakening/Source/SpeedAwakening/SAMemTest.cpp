// 内存自测：-SAMemTest（配 -SALimit）。静止 → 起点与全路线最远点之间瞬移往返 3 次 → 车库翻完全部车型 → 入夜再天亮，每步输出 SA_MT 与引擎显存统计。
#include "CoreMinimal.h"
#include "SAGameMode.h"
#include "SACar.h"
#include "SAGarage.h"
#include "SACity.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "EngineUtils.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Engine/StaticMesh.h"
#include "UObject/UObjectArray.h"
#include "UObject/UObjectIterator.h"

namespace
{
	int32 Ph = -1; double Next = 0; int32 Far = 0, Cars = 0, N0 = 0, N1 = 0; double Foc = 0;
	bool Step(float)
	{
		static const bool bOn = FParse::Param(FCommandLine::Get(), TEXT("SAMemTest")); if (!bOn) return false;
		UWorld* W = GEngine && GEngine->GameViewport ? GEngine->GameViewport->GetWorld() : nullptr; ASAGameMode* G = W ? W->GetAuthGameMode<ASAGameMode>() : nullptr; if (!G || !G->Car || !G->bPlaced) return true;
		const double T = W->GetTimeSeconds(); if (Ph < 0) { Ph = 0; Next = T + 15; const FVector A = G->Route.Pos[0]; double B = 0; for (int32 I = 0; I < G->Route.Num(); ++I) if (const double D = FVector::DistSquared2D(A, G->Route.Pos[I]); D > B) { B = D; Far = I; } } if (T < Next) return true;
		auto Say = [&](const FString& N) { UE_LOG(LogTemp, Display, TEXT("SA_MT %s 物理 %.0f MB 对象 %d"), *N, FPlatformMemory::GetStats().UsedPhysical / 1048576.0, GUObjectArray.GetObjectArrayNumMinusAvailable()); GEngine->Exec(W, TEXT("Mem FromReport")); };
		auto Go = [&](int32 I) { const double T0 = FPlatformTime::Seconds(); G->Safe = I; G->ResetCar(); FHitResult H; const FVector P = G->Car->GetActorLocation(); UE_LOG(LogTemp, Display, TEXT("SA_MT 瞬移到 %d 用时 %.0f ms 轮下有地 %d"), I, (FPlatformTime::Seconds() - T0) * 1000, W->LineTraceSingleByChannel(H, P + FVector(0, 0, 50), P - FVector(0, 0, 400), ECC_Visibility, FCollisionQueryParams(NAME_None, false, G->Car))); };
		if (Ph == 0) Say(TEXT("静止"));
		if (Ph >= 1 && Ph <= 6) Say(FString::Printf(TEXT("%s第%d次"), Ph % 2 ? TEXT("去") : TEXT("回"), (Ph + 1) / 2));
		if (Ph < 6) { Go(Ph % 2 ? 0 : Far); Next = T + 5; ++Ph; return true; }
		const int32 N = FSACarSpec::All().Num();
		if (Ph == 6) { G->OpenGarage(); ++Ph; Next = T + 1; return true; }
		if (Ph == 7) { if (Cars < N) { const double T0 = FPlatformTime::Seconds(); G->Car->SetModel(G->Car->GetModel() + 1); UE_LOG(LogTemp, Display, TEXT("SA_MT 换车 %d 用时 %.0f ms"), ++Cars, (FPlatformTime::Seconds() - T0) * 1000); Next = T + .8; return true; } Say(TEXT("车库翻完")); G->CloseGarage(); ++Ph; Next = T + 4; return true; }
		TActorIterator<ASACity> C(W); if (Ph == 8) { Say(TEXT("离开车库")); { int32 K = 0; FString Nm; for (TObjectIterator<UStaticMesh> I; I; ++I) if (I->GetName().StartsWith(TEXT("K")) && !I->GetName().Contains(G->Car->Vis->Spec().Id)) { if (!K++) Nm = I->GetPathName(); } UE_LOG(LogTemp, Display, TEXT("SA_MT 残留别车零件 %d 例 %s"), K, *Nm); if (K && FParse::Param(FCommandLine::Get(), TEXT("SARefs"))) GEngine->Exec(W, *(TEXT("obj refs shortest name=") + Nm)); } if (C) C->SetTime(ESATime::Night); ++Ph; Next = T + 4; return true; }
		if (Ph == 9) { Say(TEXT("夜")); if (C) C->SetTime(ESATime::Day); ++Ph; Next = T + 4; return true; }
		auto Isms = [&] { int32 K = 0; if (C) { TInlineComponentArray<UInstancedStaticMeshComponent*> A(*C); for (auto* X : A) K += X->IsRegistered(); } return K; };
		if (Ph == 10)
		{
			Say(TEXT("回到白天")); int32 Miss = 0; FHitResult H; for (int32 I = 0; I < G->Route.Num(); ++I) Miss += !W->LineTraceSingleByChannel(H, G->Route.Pos[I] + FVector(0, 0, 150), G->Route.Pos[I] - FVector(0, 0, 300), ECC_Visibility, FCollisionQueryParams(NAME_None, true, G->Car));
			UE_LOG(LogTemp, Display, TEXT("SA_MT 全路线 %d 点缺地面 %d"), G->Route.Num(), Miss); N0 = Isms(); Foc = T + 8; Ph = 11; return true;
		}
		// 关注点：车不动，报一个 1.5 公里外的点 8 秒，那里应换成全细节；停报 4 秒后应换回
		if (Ph == 11) { if (T < Foc) { if (C) C->Focus(G->Car->GetActorLocation() + FVector(-120000, 60000, 0)); return true; } N1 = Isms(); Ph = 12; Next = T + 4; return true; }
		UE_LOG(LogTemp, Display, TEXT("SA_MT 关注点 实例组件 %d → %d → %d"), N0, N1, Isms()); FPlatformMisc::RequestExit(false); return false;
	}
	FTSTicker::FDelegateHandle H = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateStatic(&Step));
}
