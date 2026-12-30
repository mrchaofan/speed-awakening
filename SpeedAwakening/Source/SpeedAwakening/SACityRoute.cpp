// 赛事换路线时城市的配合：常驻全细节的走廊改到新路线；赛道上清空车流。都在黑幕下进行，由 USARace 调用。
#include "SACity.h"
#include "SAChassis.h"
#include "SAProps.h"
#include "SAWorldBuilder.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

/** 新走廊按构件重新合并（与开局同样的做法），分帧注册；全部就绪后一次切换，再撤旧的。旧走廊里不再需要的格换成简化版，之后照常随车换精度 */
void ASACity::SetCorridor(const FSARoute& R)
{
	float Corr = 260.f; FParse::Value(FCommandLine::Get(), TEXT("SACorridor="), Corr); if (!bRace || Corr <= 0 || CorBusy || !Tiles.Num() || !R.Num()) return; constexpr float S = 20000.f;
	CorWant.Reset(); TArray<FIntPoint> Drop; int32 Add = 0;
	for (auto& [K, T] : Tiles)
	{
		bool b = false; const FVector2D C((K.X - 49.5f) * S, (K.Y - 49.5f) * S); for (int32 I = 0; I < R.Num() && !b; I += 3) { const float Dx = FMath::Max(FMath::Abs(R.Pos[I].X - C.X) - S / 2, 0.f), Dy = FMath::Max(FMath::Abs(R.Pos[I].Y - C.Y) - S / 2, 0.f); b = Dx * Dx + Dy * Dy < FMath::Square(Corr * 100.f); }
		if (b) CorWant.Add(K); if (b && !T.bCorridor) ++Add; if (!b && T.bCorridor) Drop.Add(K);
	}
	if (!Add && !Drop.Num()) return; TMap<int32, TArray<int32>> M; for (const FIntPoint& K : CorWant) for (auto& [P, A] : Tiles[K].Near) M.FindOrAdd(P).Append(A); CorTodo.Reset(); for (auto& [P, A] : M) CorTodo.Emplace(P, MoveTemp(A));
	TArray<FSoftObjectPath> Z; for (const FIntPoint& K : Drop) { const FString N = FString::Printf(TEXT("Z_%d_%d"), K.X, K.Y); if (FPackageName::DoesPackageExist(TEXT("/Game/City/Meshes/") + N)) Z.Emplace(TEXT("/Game/City/Meshes/") + N + TEXT(".") + N); }
	CorNew.Reset(); CorBusy = 1; CorT0 = FPlatformTime::Seconds(); CorH = Z.Num() ? FSAStream::Load(MoveTemp(Z), nullptr) : nullptr; UE_LOG(LogTemp, Display, TEXT("SA_ROUTE 走廊 %d 格 新增 %d 退出 %d 构件 %d 组"), CorWant.Num(), Add, Drop.Num(), CorTodo.Num());
}
void ASACity::TickCorridor()
{
	Sweep(); if (!CorBusy) return; const double T0 = FPlatformTime::Seconds();
	if (CorBusy == 1)
	{
		while (CorTodo.Num() && FPlatformTime::Seconds() - T0 < .012) { const auto P = CorTodo.Pop(); CorNew.Add(Spawn(P.Key, P.Value)); }   // 黑幕下每帧最多 12 ms
		if (CorTodo.Num() || (CorH && !CorH->HasLoadCompleted())) return;
		int32 NZ = 0; for (auto& [K, T] : Tiles)
		{
			const bool b = CorWant.Contains(K); if (b == T.bCorridor) continue; T.bCorridor = b; Queue.RemoveAll([&](const TPair<FIntPoint, int32>& Q) { return Q.Key == K; });
			for (auto* L : { &T.NearC, &T.FarC }) { for (auto& C : *L) if (C.IsValid()) { if (auto* X = Cast<UInstancedStaticMeshComponent>(C.Get())) X->ClearInstances(); else if (auto* Y = Cast<UStaticMeshComponent>(C.Get())) Keep.Remove(Y->GetStaticMesh()); C->DestroyComponent(); } FSAStream::Get().Junk(L->Num()); L->Empty(); } T.bNear = false; if (b) continue;
			for (auto& [P, A] : T.Far) T.FarC.Add(Spawn(P, A)); const FString N = FString::Printf(TEXT("Z_%d_%d"), K.X, K.Y);
			if (UStaticMesh* Z = Cast<UStaticMesh>(FSoftObjectPath(TEXT("/Game/City/Meshes/") + N + TEXT(".") + N).ResolveObject())) { Keep.Add(Z); UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this); C->SetMobility(EComponentMobility::Static); C->SetupAttachment(RootComponent); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetStaticMesh(Z); C->RegisterComponent(); T.FarC.Add(C); ++NZ; }
		}
		CorH.Reset(); CorOld = MoveTemp(CorC); CorC = MoveTemp(CorNew); TileClock = 1; CorBusy = 2; UE_LOG(LogTemp, Display, TEXT("SA_ROUTE 切换走廊 %.2f s 简化格 %d"), FPlatformTime::Seconds() - CorT0, NZ); return;
	}
	if (CorBusy == 2) { CorBusy = 3; return; }   // 让换精度的检查先跑一遍，车附近的格补上全细节
	while (CorOld.Num() && FPlatformTime::Seconds() - T0 < .008) if (auto* X = Cast<UInstancedStaticMeshComponent>(CorOld.Pop().Get())) { X->ClearInstances(); X->DestroyComponent(); FSAStream::Get().Junk(1); }
	if (!CorOld.Num() && !Queue.Num()) { CorBusy = 0; UE_LOG(LogTemp, Display, TEXT("SA_ROUTE 走廊就绪 %.2f s 走廊组件 %d"), FPlatformTime::Seconds() - CorT0, CorC.Num()); }
}

/** 比赛时把会经过赛道的车流收走（其余道路照常），结束后由车流自己的“看不见才补回”逻辑慢慢恢复 */
void ASACity::CloseRoad(const FSARoute* R)
{
	Closed.Reset(); if (!R) return; TSet<FIntVector> Cell; auto Key = [](const FVector& P) { return FIntVector(FMath::FloorToInt(P.X / 1000), FMath::FloorToInt(P.Y / 1000), FMath::FloorToInt(P.Z / 500)); };
	for (const FVector& P : R->Pos) for (int32 X = -1; X <= 1; ++X) for (int32 Y = -1; Y <= 1; ++Y) for (int32 Z = 0; Z <= 1; ++Z) Cell.Add(Key(P + FVector(X * 900, Y * 900, Z * 300 - 150)));
	int32 NL = 0, NM = 0; for (const FLoop& L : Loops) { bool b = false; for (int32 I = 0; I < L.P.Num() && !b; ++I) b = Cell.Contains(Key(L.P[I])); Closed.Add(b); NL += b; }
	NM = Sweep();
	UE_LOG(LogTemp, Display, TEXT("SA_ROUTE 赛道清场 路线 %d/%d 车 %d"), NL, Loops.Num(), NM);
}
/** 收走封闭路线上的车。车流每隔一会儿会在看不见的地方补车，补到赛道上的下一帧就再收走，不用改车流代码 */
int32 ASACity::Sweep()
{
	int32 NM = 0; if (!Closed.Num()) return 0;
	for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) for (int32 I = 0; I < Fleets[K].M.Num(); ++I)
	{
		FMover& M = Fleets[K].M[I]; if (M.bGone || !Closed.IsValidIndex(M.Loop) || !Closed[M.Loop]) continue; if (M.bOut && Rigs.IsValidIndex(M.Rig) && Rigs[M.Rig]) Rigs[M.Rig]->Sleep(); M.bOut = false; M.Rig = -1; M.bGone = true; M.V = M.OffV = 0; Fleets[K].T[I] = Fleets[K].Prev[I] = FTransform(FQuat::Identity, FVector(0, 0, -50000), FVector(1e-4)); ++NM;
	}
	return NM;
}
int32 ASACity::Hush()
{
	int32 N = 0; if (QuietR <= 0) return 0; const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || !PC->PlayerCameraManager) return 0; const FVector Eye = PC->PlayerCameraManager->GetCameraLocation();
	for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) for (int32 I = 0; I < Fleets[K].M.Num(); ++I)
	{
		FMover& M = Fleets[K].M[I]; if (M.bGone || M.bOut) continue; const FVector P = Fleets[K].T[I].GetLocation(); if (FVector::DistSquared(P, QuietP) > QuietR * QuietR) continue;
		if (const double De = FVector::Dist(P, Eye); De < 30000 && Seen(P, 400)) { FHitResult H; if (De < 20000 || !GetWorld()->LineTraceSingleByChannel(H, Eye, P + FVector(0, 0, 150), ECC_Visibility, FCollisionQueryParams(NAME_None, false, PC->GetPawn()))) continue; }   // 在画面里的：200 m 内不动，200~300 m 被挡住才收，300 m 外夜里只剩几个像素，直接收
		M.Rig = -1; M.bGone = true; M.V = M.OffV = 0; Fleets[K].T[I] = Fleets[K].Prev[I] = FTransform(FQuat::Identity, FVector(0, 0, -50000), FVector(1e-4)); ++N;
	}
	return N;
}
/** 开赛前把撞坏、撞倒的街具、护栏和躲开的行人全部复原（只在黑幕下调用），免得横杆、路障挡在赛道上，也让每一局条件相同 */
int32 ASACity::Mend()
{
	int32 N = 0; for (FGroup& X : PropG) { for (ASAProp* A : X.A) if (A) A->Sleep(); if (X.bBroken && X.R.Part >= 0) { HidePart(X.R, false); ++N; } } PropG.Reset();
	for (FDodge& X : Dodges) { if (UInstancedStaticMeshComponent* C = X.C.Get()) C->DestroyComponent(); HidePart(X.R, false); ++N; } Dodges.Reset();
	for (const auto& [K, P] : GoneP) { HidePart({ K.X, K.Y }, false); ++N; } GoneP.Reset();
	for (const int32 I : GuardBad) { for (uint8& B : Guards[I].Bad) B = 0; RebuildGuard(I); ++N; } GuardBad.Reset(); Restored += N; return N;
}
