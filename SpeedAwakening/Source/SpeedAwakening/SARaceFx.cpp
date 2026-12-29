// 比赛画面：光门、起点光圈、弯前箭头、幽灵车。几何一次生成，每帧只改材质参数；同屏最多两道门。
#include "SARace.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"

namespace
{
	// 洪崖洞檐灯的暖金做主色，轻轨霓虹的品红点缀；终点用青白
	const FColor Gold(255, 160, 52), Pink(255, 62, 140), Cyan(60, 225, 255), White(255, 246, 225);
	using FB = ASARaceFx::FMeshB; const TCHAR* NeonPath = TEXT("/Game/Race/M_RaceNeon.M_RaceNeon");
	void Quad(FB& M, const FVector& A, const FVector& B, const FVector& C, const FVector& D, FColor K0, FColor K1, const FVector2D (&U)[4])
	{
		const int32 I = M.V.Num(); const FVector N = FVector::CrossProduct(B - A, D - A).GetSafeNormal(); int32 J = 0; for (const FVector& X : { A, B, C, D }) { M.V.Add(X); M.N.Add(N); M.U.Add(U[J]); M.C.Add(J < 2 ? K0 : K1); ++J; } for (int32 X : { 0, 1, 2, 0, 2, 3 }) M.F.Add(I + X);
	}
	/** 灯管：六棱柱实芯（UV.y=1）加一片正对来车的柔光（UV.y=0，沿 UV.x 高斯衰减） */
	void Tube(FB& M, const TArray<FVector>& P, float R, float Halo, FColor C, const FVector& Face)
	{
		static const FVector2D Core[4] = { { .5, 1 }, { .5, 1 }, { .5, 1 }, { .5, 1 } }, Soft[4] = { { 0, 0 }, { 0, 0 }, { 1, 0 }, { 1, 0 } };
		for (int32 I = 0; I + 1 < P.Num(); ++I)
		{
			const FVector T = (P[I + 1] - P[I]).GetSafeNormal(), S = FVector::CrossProduct(T, Face).GetSafeNormal(), Q = FVector::CrossProduct(S, T);
			for (int32 K = 0; K < 6; ++K) { const float A = K * PI / 3, B = A + PI / 3; const FVector O0 = (S * FMath::Cos(A) + Q * FMath::Sin(A)) * R, O1 = (S * FMath::Cos(B) + Q * FMath::Sin(B)) * R; Quad(M, P[I] + O0, P[I + 1] + O0, P[I + 1] + O1, P[I] + O1, C, C, Core); }
			if (Halo > 0) Quad(M, P[I] - S * Halo, P[I + 1] - S * Halo, P[I + 1] + S * Halo, P[I] + S * Halo, C, C, Soft);
		}
	}
}

ASARaceFx::ASARaceFx()
{
	PrimaryActorTick.bCanEverTick = false; RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root")); RootComponent->SetMobility(EComponentMobility::Movable);
	Ghost = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Ghost")); Ghost->SetupAttachment(RootComponent); Ghost->SetMobility(EComponentMobility::Movable); Ghost->SetCollisionEnabled(ECollisionEnabled::NoCollision); Ghost->SetCastShadow(false); Ghost->SetVisibility(false); Ghost->bReceivesDecals = false; Ghost->SetAffectDynamicIndirectLighting(false);
}
FString ASARaceFx::GateInfo(int32 I) const { return GateC.IsValidIndex(I) ? FString::Printf(TEXT("可见 %d 亮度 %.2f 最近渲染 %d 位置 %s 包围 %s"), GateC[I]->IsVisible(), Amt[I], GateC[I]->WasRecentlyRendered(.5f), *GateC[I]->GetComponentLocation().ToCompactString(), *GateC[I]->Bounds.BoxExtent.ToCompactString()) : FString(); }
bool ASARaceFx::GhostShown() const { return Ghost->IsVisible(); }
bool ASARaceFx::Ground(const FVector& P, float Up, float Dn, float& Z) const { FHitResult H; if (!GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, Up), P - FVector(0, 0, Dn), ECC_Visibility) || H.ImpactNormal.Z < .7f) return false; Z = H.ImpactPoint.Z; return true; }

UProceduralMeshComponent* ASARaceFx::Make(const FMeshB& M, const FVector& O, UMaterialInstanceDynamic*& Mid, float Cull)
{
	auto* C = NewObject<UProceduralMeshComponent>(this); C->SetupAttachment(RootComponent); C->SetMobility(EComponentMobility::Movable); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetCastShadow(false); C->bReceivesDecals = false; C->SetAffectDynamicIndirectLighting(false); C->bUseAsyncCooking = true; C->SetCullDistance(Cull); C->SetTranslucentSortPriority(1);
	C->RegisterComponent(); C->SetWorldLocation(O); C->CreateMeshSection(0, M.V, M.F, M.N, M.U, M.C, TArray<FProcMeshTangent>(), false); UMaterialInterface* Mt = LoadObject<UMaterialInterface>(nullptr, NeonPath); if (Mt) { Mid = UMaterialInstanceDynamic::Create(Mt, this); C->SetMaterial(0, Mid); } return C;
}

/** 整条路线的光门与弯前箭头。门形取吊脚楼的翘檐：两根立柱、一道带翘角的檐线，中间整个空着 */
void ASARaceFx::Course(const FSARoute& Rt, const TArray<FSAGate>& G)
{
	Clear(); Fade.SetNumZeroed(G.Num()); Amt.SetNumZeroed(G.Num());
	for (int32 K = 0; K < G.Num(); ++K)
	{
		const FSAGate& X = G[K]; const bool bEnd = K == G.Num() - 1; const FColor A = bEnd ? Cyan : Gold, B = bEnd ? White : Pink; FMeshB M; float Zl = 0, Zr = 0; const FVector U = FVector::UpVector, F = -X.D;
		if (!Ground(X.C - X.R * X.WL, 200, 300, Zl)) Zl = X.C.Z; if (!Ground(X.C + X.R * X.WR, 200, 300, Zr)) Zr = X.C.Z; Zl -= X.C.Z; Zr -= X.C.Z; const FVector L = -X.R * X.WL, R = X.R * X.WR; const float T = X.Top, W = X.WL + X.WR;
		Tube(M, { L + U * Zl, L + U * T }, 13, 72, A, F); Tube(M, { R + U * Zr, R + U * T }, 13, 72, A, F);
		// 檐线：中间平、两端挑出并翘起；下面再压一道细线
		auto Eave = [&](float H, float Out, float Up) { TArray<FVector> P; for (int32 I = 0; I <= 24; ++I) { const float S = I / 12.f - 1, E = FMath::Pow(FMath::Abs(S), 5.f); P.Add(FMath::Lerp(L, R, .5f + .5f * S * (1 + 2 * Out / W)) + U * (H + Up * E)); } return P; };
		const float Room = FMath::Clamp((T - 330) / 190, .25f, 1.f); Tube(M, Eave(T, 60 * Room, 70 * Room), 13, 78, A, F); Tube(M, Eave(T - 62, 18, 26 * Room), 9, 46, B, F);
		if (bEnd) Tube(M, Eave(T + 40, 90 * Room, 90 * Room), 10, 60, A, F);
		// 地上一道贴地光带
		static const FVector2D Sf[4] = { { 0, 0 }, { 0, 0 }, { 1, 0 }, { 1, 0 } }; FVector P0, P1; bool bWas = false; const int32 N = FMath::CeilToInt(W / 100); const float Hw = bEnd ? 70 : 34;
		for (int32 I = 0; I <= N; ++I) { const FVector Q = X.C + FMath::Lerp(L, R, float(I) / N); FVector A0 = Q - X.D * Hw, A1 = Q + X.D * Hw; float Z0, Z1; const bool b = Ground(A0, 150, 200, Z0) && Ground(A1, 150, 200, Z1); if (b) { A0.Z = Z0 + 4; A1.Z = Z1 + 4; A0 -= X.C; A1 -= X.C; if (bWas) Quad(M, P0, A0, A1, P1, B, B, Sf); P0 = A0; P1 = A1; } bWas = b; }
		UMaterialInstanceDynamic* Mi = nullptr; UProceduralMeshComponent* C = Make(M, X.C, Mi, 60000); C->SetVisibility(false); GateC.Add(C); GateM.Add(Mi);
	}
	// 箭头：前方 45 m 内要转 30° 以上的地方，每 15 m 一枚，画在路中，贴着真实路面
	FMeshB M; const int32 N = Rt.Num(); const FVector O = Rt.Pos[0]; static const FVector2D Core[4] = { { .5, 1 }, { .5, 1 }, { .5, 1 }, { .5, 1 } }; int32 Num = 0;
	for (int32 I = 10; I < N - 5; I += 5)
	{
		const FVector D = Rt.Dir(I), E = Rt.Dir((I + 15) % N); if (FMath::Abs(FMath::FindDeltaAngleDegrees(D.Rotation().Yaw, E.Rotation().Yaw)) < 30) continue; const FVector Rg = FVector::CrossProduct(FVector::UpVector, D).GetSafeNormal(); auto At = [&](float X, float Y, FVector& P) { P = Rt.Pos[I] + D * X + Rg * Y; float Z; if (!Ground(P, 120, 150, Z)) return false; P.Z = Z + 3.5f; P -= O; return true; };
		FVector P[6]; bool b = At(170, 0, P[0]) && At(-50, 95, P[1]) && At(-150, 95, P[2]) && At(70, 0, P[3]) && At(-150, -95, P[4]) && At(-50, -95, P[5]); if (!b) continue; const FColor C(60, 225, 255); Quad(M, P[3], P[2], P[1], P[0], C, C, Core); Quad(M, P[0], P[5], P[4], P[3], C, C, Core); ++Num;
	}
	if (Num) { UMaterialInstanceDynamic* Mi = nullptr; Arrow = Make(M, O, Mi, 0); ArrowM = Mi; if (Mi) { Mi->SetScalarParameterValue(TEXT("Amt"), .75f); Mi->SetScalarParameterValue(TEXT("Near"), 9000); } } UE_LOG(LogTemp, Display, TEXT("SA_RACE 光门 %d 箭头 %d"), GateC.Num(), Num);
}
void ASARaceFx::Clear() { for (auto& C : GateC) if (C) C->DestroyComponent(); GateC.Reset(); GateM.Reset(); Fade.Reset(); Amt.Reset(); if (Arrow) Arrow->DestroyComponent(); Arrow = nullptr; ArrowM = nullptr; Ghost->SetVisibility(false); }

/** 只亮下一道和再下一道；刚穿过的那道闪一下再熄 */
void ASARaceFx::Gates(int32 Next, float Dt)
{
	for (int32 I = 0; I < GateC.Num(); ++I)
	{
		Fade[I] = FMath::Max(Fade[I] - Dt / .5f, 0.f); const float W = I == Next ? 1.f : I == Next + 1 ? .45f : 0.f; Amt[I] = FMath::FInterpTo(Amt[I], W, Dt, 5.f); const float A = FMath::Max(Amt[I], Fade[I]); const bool b = A > .02f; if (GateC[I]->IsVisible() != b) GateC[I]->SetVisibility(b);
		if (b && GateM[I]) { GateM[I]->SetScalarParameterValue(TEXT("Amt"), A); GateM[I]->SetScalarParameterValue(TEXT("Flash"), Fade[I]); }
	}
}

/** 起点光圈：贴地双环、一圈向上淡出的矮光幕，四角各一小段灯管。地面没载好返回 false，稍后再试 */
bool ASARaceFx::Ring(int32 Id, const FStart& S)
{
	if (RingC.Contains(Id)) return true; float Z; if (!Ground(S.P, 150, 300, Z)) return false; FMeshB M; const FVector O(S.P.X, S.P.Y, Z); const int32 N = 48; static const FVector2D Sf[4] = { { 0, 0 }, { 0, 0 }, { 1, 0 }, { 1, 0 } }, Up[4] = { { .5, 0 }, { .5, 0 }, { 1, 0 }, { 1, 0 } };
	// 从车头方向往两边量地面高度，遇到路缘、护栏的跳变就沿用前一点，光圈不会爬上护栏
	float Hz[48]; const int32 I0 = (FMath::RoundToInt(S.Yaw / 360 * N) % N + N) % N; for (int32 Sg : { 1, -1 }) { float Zp = Z; for (int32 K = 0; K <= N / 2; ++K) { const int32 J = (I0 + Sg * K + N) % N; const float A = J * 2 * PI / N; float H; if (Ground(O + FVector(FMath::Cos(A), FMath::Sin(A), 0) * 430, 80, 110, H) && FMath::Abs(H - Zp) < (K ? 16 : 60)) Zp = H; if (Sg > 0 || K < N / 2) Hz[J] = Zp; } }
	auto At = [&](int32 I, float R) { const float A = I * 2 * PI / N; FVector P = O + FVector(FMath::Cos(A), FMath::Sin(A), 0) * R; P.Z = FMath::Lerp(Z, Hz[I % N], R / 430) + 4; return P - O; };
	for (int32 I = 0; I < N; ++I)
	{
		Quad(M, At(I, 395), At(I + 1, 395), At(I + 1, 455), At(I, 455), Gold, Gold, Sf); if (I % 4 < 3) Quad(M, At(I, 340), At(I + 1, 340), At(I + 1, 364), At(I, 364), Pink, Pink, Sf);
		const FVector A = At(I, 425), B = At(I + 1, 425); Quad(M, A, B, B + FVector(0, 0, 150), A + FVector(0, 0, 150), Gold, Gold, Up);
	}
	const FRotator Y(0, S.Yaw, 0); for (int32 K = 0; K < 4; ++K) { const float A = Y.Yaw * PI / 180 + PI / 4 + K * PI / 2; FVector P = O + FVector(FMath::Cos(A), FMath::Sin(A), 0) * 470; float H; P.Z = Ground(P, 80, 80, H) ? H : Z; P -= O; Tube(M, { P, P + FVector(0, 0, 230) }, 4, 26, Gold, Y.Vector()); Tube(M, { P + FVector(0, 0, 236), P + FVector(0, 0, 262) }, 4, 22, Pink, Y.Vector()); }
	UMaterialInstanceDynamic* Mi = nullptr; RingC.Add(Id, Make(M, O, Mi, 40000)); RingM.Add(Id, Mi); return true;
}
void ASARaceFx::Rings(int32 Near, float Dt)
{
	RingA = FMath::FInterpTo(RingA, Near == -2 ? 0.f : 1.f, Dt, 5.f); for (auto& [K, C] : RingC) { C->SetVisibility(RingA > .02f); if (UMaterialInstanceDynamic* M = RingM.FindRef(K)) M->SetScalarParameterValue(TEXT("Amt"), RingA * (K == Near ? 1.f : .7f)); }
}

void ASARaceFx::GhostCar(const FString& Id)
{
	Ghost->SetVisibility(false); if (Id.IsEmpty()) return; UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Game/Cars/Meshes/T_car_%s.T_car_%s"), *Id, *Id)); Ghost->SetStaticMesh(M); if (!GhostM) if (UMaterialInterface* X = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Race/M_RaceGhost.M_RaceGhost"))) GhostM = UMaterialInstanceDynamic::Create(X, this); if (M && GhostM) for (int32 I = 0; I < Ghost->GetNumMaterials(); ++I) Ghost->SetMaterial(I, GhostM);
}
/** 离玩家越近越淡，重叠时几乎看不见，不挡路 */
void ASARaceFx::GhostAt(const FTransform* T, const FVector& Me)
{
	if (Ghost->IsVisible() != (T != nullptr)) Ghost->SetVisibility(T != nullptr); if (!T) return; Ghost->SetWorldTransform(*T); const float D = FVector::Dist(T->GetLocation(), Me); if (GhostM) GhostM->SetScalarParameterValue(TEXT("Amt"), FMath::GetMappedRangeValueClamped(FVector2f(350, 1500), FVector2f(.08f, .62f), D));
}
