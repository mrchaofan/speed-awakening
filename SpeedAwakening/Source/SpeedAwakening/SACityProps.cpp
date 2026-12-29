// 街具与护栏：平时只是画面实例；车辆 0.3 秒内会碰到时才换成凸包刚体，按撞击能量决定撞飞、撞断还是撞不动。
// 撞坏的东西离开视野就清理；玩家走远后恢复原样。
#include "SACity.h"
#include "SASpots.h"
#include "SAProps.h"
#include "SAChassis.h"
#include "ProceduralMeshComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/Pawn.h"
#include "SACar.h"
#include "UnrealClient.h"
#include "Misc/Paths.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"

namespace
{
	constexpr float Cell = 1000.f, FarBack = 26000.f, ERail = 12e3f, ECurb = 60e3f;   // 钢管与立柱、混凝土底座的断开能量，焦耳，估算
	struct FBodyBox { USAChassis* C; FTransform X; FVector V; FBox B; float M; };
	/** 两个朝向盒的最大分离间距；A 按速度外推 T 秒。只比较水平四轴与竖直重叠，街具基本直立 */
	float Gap(const FBodyBox& A, float T, const FTransform& X, const FBox& B)
	{
		const FVector Pa = A.X.TransformPosition(A.B.GetCenter()) + A.V * T, Ea = A.B.GetExtent(), S = X.GetScale3D().GetAbs(), Pb = X.TransformPosition(B.GetCenter()), Eb = B.GetExtent() * S, D = Pb - Pa;
		float G = FMath::Abs(D.Z) - Ea.Z - Eb.Z; const FVector Ax[2] = { A.X.GetUnitAxis(EAxis::X), A.X.GetUnitAxis(EAxis::Y) }, Bx[2] = { X.GetUnitAxis(EAxis::X), X.GetUnitAxis(EAxis::Y) };
		for (const FVector& N : { Ax[0], Ax[1], Bx[0], Bx[1] }) G = FMath::Max(G, float(FMath::Abs(D | N) - Ea.X * FMath::Abs(Ax[0] | N) - Ea.Y * FMath::Abs(Ax[1] | N) - Eb.X * FMath::Abs(Bx[0] | N) - Eb.Y * FMath::Abs(Bx[1] | N)));
		return G;
	}
	/** 线段与外扩盒的进入比例；起点在盒内返回 -1 */
	float Slab(const FVector& A, const FVector& B, const FBox& X, float R)
	{
		const FVector Lo = X.Min - R, Hi = X.Max + R, D = B - A; float T0 = 0, T1 = 1; bool bStart = true; for (int32 I = 0; I < 3; ++I) { bStart &= A[I] >= Lo[I] && A[I] <= Hi[I]; if (FMath::Abs(D[I]) < 1e-4) { if (A[I] < Lo[I] || A[I] > Hi[I]) return 1; continue; } float U = (Lo[I] - A[I]) / D[I], V = (Hi[I] - A[I]) / D[I]; if (U > V) Swap(U, V); T0 = FMath::Max(T0, U); T1 = FMath::Min(T1, V); }
		return bStart ? -1 : T0 > T1 ? 1 : T0;
	}
	FIntPoint KeyOf(const FVector& P) { return FIntPoint(FMath::FloorToInt(P.X / Cell), FMath::FloorToInt(P.Y / Cell)); }
	const FBox PersonBox(FVector(-28, -28, 0), FVector(28, 28, 172)), BushBox(FVector(-95, -95, 0), FVector(95, 95, 165));
	const FVector2D Prof[6] = { { 0, -10 }, { 0, 50 }, { 6, 58 }, { 29, 58 }, { 35, 50 }, { 35, -120 } };   // 底座截面：朝外、高度（厘米），与 guard_segments.py 相同
}

// ---------- 索引 ----------
FTransform ASACity::RefT(const FRef& R) const { return Parts[R.Part].T[R.Id]; }
void ASACity::IndexProps()
{
	const auto& All = FSAPropSpec::All(); if (FParse::Param(FCommandLine::Get(), TEXT("SANoProps"))) return;
	for (int32 K = 0; K < Parts.Num(); ++K)
	{
		const FPart& P = Parts[K]; const FSAPropSpec* S = All.Find(P.Name); const bool bMan = P.Name.StartsWith(TEXT("H_s")), bBush = P.Name == TEXT("V_bush"); if (!S && !bMan && !bBush) continue; if (S) PropOf.Add(K, S);
		for (const FSAPiece& X : S ? S->P : TArray<FSAPiece>()) if (X.Mesh != P.Name) PieceM.FindOrAdd(X.Mesh) = LoadObject<UStaticMesh>(nullptr, *(TEXT("/Game/City/Meshes/") + X.Mesh + TEXT(".") + X.Mesh));
		for (int32 I = 0; I < P.T.Num(); ++I) { const FBox B = (S ? S->Box : bMan ? PersonBox : BushBox).TransformBy(P.T[I]); const FIntPoint A = KeyOf(B.Min), Z = KeyOf(B.Max); for (int32 X = A.X; X <= Z.X; ++X) for (int32 Y = A.Y; Y <= Z.Y; ++Y) Grid.FindOrAdd(FIntPoint(X, Y)).Add({ K, I }); }
	}
	UE_LOG(LogTemp, Display, TEXT("SA_PROP 可撞构件 %d 种 网格 %d 单件网格 %d"), PropOf.Num(), Grid.Num(), PieceM.Num());
}
/** Spawn 每建一个实例组件都登记，撞坏的在重建时保持隐藏 */
void ASACity::Track(int32 Part, const TArray<int32>& Ids, UInstancedStaticMeshComponent* C)
{
	const FString& N = Parts[Part].Name; if (!FSAPropSpec::All().Contains(N) && !N.StartsWith(TEXT("H_s"))) return; auto& W = WhereC.FindOrAdd(Part); if (W.Num() < Parts[Part].T.Num()) W.SetNum(Parts[Part].T.Num());
	for (int32 I = 0; I < Ids.Num(); ++I) { W[Ids[I]] = { C, I }; if (Hidden.Contains(FIntPoint(Part, Ids[I]))) HidePart({ Part, Ids[I] }, true); }
}
void ASACity::HidePart(const FRef& R, bool bOut)
{
	const FIntPoint K(R.Part, R.Id); if (bOut) Hidden.Add(K); else Hidden.Remove(K); const auto* W = WhereC.Find(R.Part); if (!W || !W->IsValidIndex(R.Id)) return; UInstancedStaticMeshComponent* C = (*W)[R.Id].Key.Get(); if (!C) return;
	FTransform X = RefT(R); if (bOut) X.SetScale3D(FVector(1e-4)); C->UpdateInstanceTransform((*W)[R.Id].Value, X, true, true, true);
	if (Parts[R.Part].Name == TEXT("F_lamp")) { const FVector H = RefT(R).TransformPosition(FVector(0, 220, 900)); for (int32 I = 0; I < Lamps.Num(); ++I) if (FVector::DistSquared(Lamps[I], H) < 300.f * 300.f) { if (bOut) LampOff.Add(I); else LampOff.Remove(I); } }
}

// ---------- 视野与相机遮挡 ----------
bool ASACity::Seen(const FVector& P, float R) const
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || !PC->PlayerCameraManager) return false; const FVector L = PC->PlayerCameraManager->GetCameraRotation().UnrotateVector(P - PC->PlayerCameraManager->GetCameraLocation()); if (L.SizeSquared() < FMath::Square(R + 300)) return true;
	const float Th = FMath::Tan(FMath::DegreesToRadians(PC->PlayerCameraManager->GetFOVAngle() * .5f)) * 1.12f, X = L.X; if (X < -R) return false; const float Sh = FMath::Sqrt(1 + Th * Th); return FMath::Abs(L.Y) < X * Th + R * Sh && FMath::Abs(L.Z) < X * Th * .75f + R * Sh;
}
float ASACity::Clear(const FVector& A, const FVector& B, float R) const
{
	// 定点检查（A≈B）时压在膨胀盒里就算碰到；扫掠时才允许从里面往外走
	bInsideHit = false; float T = 1; auto Test = [&](const FTransform& X, const FBox& Bx) { const FVector S = X.GetScale3D().GetAbs(); const FVector P = X.InverseTransformPositionNoScale(A), Q = X.InverseTransformPositionNoScale(B); const FBox Y(Bx.Min * S, Bx.Max * S); float U = Slab(P, Q, Y, R); if (U < 0 && R > 0 && FVector::DistSquared(A, B) < 1) { T = 0; return; } if (U < 0 && R > 0) U = Slab(P, Q, Y, 0); if (U < 0) { bInsideHit = true; U = 1; } T = FMath::Min(T, U); };
	const FVector C = (A + B) * .5f; const float Rr = FVector::Dist(A, B) * .5f + R;
	for (const FFleet& F : Fleets) { const float L = F.bCar ? (F.bReal ? 235 : 560) : 30, W = F.bCar ? (F.bReal ? 92 : 130) : 28, H = F.bCar ? (F.bReal ? 145 : 305) : 172; const FBox Bx(FVector(-L, -W, 0), FVector(L, W, H)); const float Q = FMath::Square(Rr + L + 100); for (int32 I = 0; I < F.T.Num(); ++I) if (!F.M[I].bOut && !F.M[I].bGone && FVector::DistSquared(F.T[I].GetLocation(), C) < Q) Test(F.T[I], Bx); }
	if (const auto* Sp = GetWorld()->GetSubsystem<USASpots>()) Sp->Bodies(C, Rr + 350, [&](const FTransform& X, const FVector2D& D) { Test(X, FBox(FVector(-D.X, -D.Y, 0), FVector(D.X, D.Y, 145))); });   // 停车点的车与旧车
	for (const FParked& P : Parked) for (int32 I = 0; I < P.Out.Num(); ++I) if (!P.Out[I] && FVector::DistSquared(Parts[P.Part].T[I].GetLocation(), C) < FMath::Square(Rr + 350)) Test(Parts[P.Part].T[I], FBox(FVector(-235, -92, 0), FVector(235, 92, 145)));
	const FIntPoint K0 = KeyOf(C - FVector(Rr)), K1 = KeyOf(C + FVector(Rr)); for (int32 X = K0.X; X <= K1.X; ++X) for (int32 Y = K0.Y; Y <= K1.Y; ++Y) if (const auto* G = Grid.Find(FIntPoint(X, Y))) for (const FRef& Q : *G)
	{
		if (Hidden.Contains(FIntPoint(Q.Part, Q.Id))) continue; const FTransform M = RefT(Q); if (FMath::Abs(M.GetLocation().Z - C.Z) > 2500) continue; if (const auto* S = PropOf.Find(Q.Part)) { for (const FSAPiece& Pc : (*S)->P) for (const FBox& H : Pc.HB) Test(M, H.ShiftBy(Pc.Off)); } else Test(M, Parts[Q.Part].Name == TEXT("V_bush") ? BushBox : PersonBox);
	}
	return T;
}

// ---------- 护栏 ----------
void ASACity::LoadGuards(const FString& File, const TMap<FString, UStaticMeshComponent*>& Comp)
{
	TArray<uint8> B; if (FParse::Param(FCommandLine::Get(), TEXT("SANoProps")) || !FFileHelper::LoadFileToArray(B, *File) || FMemory::Memcmp(B.GetData(), "SAGD", 4)) return; const uint8* P = B.GetData() + 4; auto I = [&] { int32 V; FMemory::Memcpy(&V, P, 4); P += 4; return V; }; const int32 N = I(); int32 Ns = 0;
	for (int32 K = 0; K < N; ++K)
	{
		const FString Nm = UTF8_TO_TCHAR(reinterpret_cast<const char*>(P)); P += 32; FGuard G; G.Seg.SetNum(I()); G.Bad.SetNumZeroed(G.Seg.Num()); if (auto* const* C = Comp.Find(Nm)) G.C = *C; if (auto* const* C = Comp.Find(TEXT("C_") + Nm)) G.K = *C; G.At = FVector::ZeroVector;
		for (int32 S = 0; S < G.Seg.Num(); ++S) { const int32 M = I(); G.Seg[S].Append(reinterpret_cast<const float*>(P), M * 5); P += M * 20; const float *A = &G.Seg[S][0], *Z = &G.Seg[S][(M - 1) * 5]; const FVector C((A[0] + Z[0]) * .5f, (A[1] + Z[1]) * .5f, (A[4] + Z[4]) * .5f); G.At += C / G.Seg.Num(); if (G.C.IsValid()) GuardGrid.FindOrAdd(KeyOf(C)).Add(FIntPoint(Guards.Num(), S)); ++Ns; }
		Guards.Add(MoveTemp(G));
	}
	int32 Nh = 0; if (P + 4 + Ns <= B.GetData() + B.Num() && !FMemory::Memcmp(P, "SAGC", 4)) { P += 4; for (FGuard& G : Guards) { G.Hard.Append(P, G.Seg.Num()); P += G.Seg.Num(); for (uint8 X : G.Hard) Nh += X; } }   // 逐段级别，close_city.py 写入
	UE_LOG(LogTemp, Display, TEXT("SA_PROP 护栏 %d 块 %d 段 撞不动 %d"), N, Ns, Nh);
}
namespace
{
	/** 由骨架生成几何。Part 1 底座（含路面以下裙边），2 钢管，4 断口残桩；Org 为局部原点 */
	struct FGeo { TArray<FVector> V, N; TArray<int32> F; TArray<FColor> C; TArray<FVector2D> U; };
	void Quad(FGeo& G, const FVector& A, const FVector& B, const FVector& C, const FVector& D, const FVector& Out, FColor Col)
	{
		const int32 O = G.V.Num(); FVector N = FVector::CrossProduct(B - A, C - A); if (N.SizeSquared() < 1e-3) N = FVector::CrossProduct(C - A, D - A); const bool bRev = (N | Out) > 0; N = N.GetSafeNormal() * (bRev ? 1 : -1); for (const FVector& X : { A, B, C, D }) { G.V.Add(X); G.N.Add(N); G.C.Add(Col); G.U.Add(FVector2D::ZeroVector); }
		if (bRev) G.F.Append({ O, O + 2, O + 1, O, O + 3, O + 2 }); else G.F.Append({ O, O + 1, O + 2, O, O + 2, O + 3 });
	}
	FVector Pt(const float* R, float X, float H) { return FVector(R[0] + R[2] * X, R[1] + R[3] * X, R[4] + H); }
	void Curb(FGeo& G, const TArray<float>& S, float Lo, float Hi, const FVector& Org, bool bEnd0, bool bEnd1)
	{
		const int32 M = S.Num() / 5; auto P = [&](const float* R, int32 I) { return Pt(R, Prof[I].X, FMath::Clamp(float(Prof[I].Y), Lo, Hi)) - Org; }; auto Mid = [&](const float* R) { return Pt(R, 17.5f, (Lo + Hi) * .5f) - Org; };
		for (int32 K = 0; K + 1 < M; ++K) { const float *A = &S[K * 5], *B = A + 5; const FVector C = (Mid(A) + Mid(B)) * .5f; for (int32 I = 0; I < 6; ++I) { const int32 J = (I + 1) % 6; const FVector a = P(A, I), b = P(A, J), c = P(B, J), d = P(B, I); if ((a - b).SizeSquared() < .01) continue; Quad(G, a, b, c, d, (a + c) * .5f - C, FColor::White); } }
		for (int32 E = 0; E < 2; ++E) if (E ? bEnd1 : bEnd0) { const float* R = &S[E ? (M - 1) * 5 : 0]; const FVector D = (Mid(&S[(M - 1) * 5]) - Mid(&S[0])).GetSafeNormal() * (E ? 1 : -1); Quad(G, P(R, 0), P(R, 1), P(R, 4), P(R, 5), D, FColor::White); Quad(G, P(R, 1), P(R, 2), P(R, 3), P(R, 4), D, FColor::White); }
	}
	void Tubes(FGeo& G, const TArray<float>& S, const FVector& Org, bool bEnd0, bool bEnd1)
	{
		const int32 M = S.Num() / 5; const FColor Col(140, 147, 153, 107); for (float H : { 80.f, 102.f }) { auto P = [&](const float* R, int32 I) { const float A = I * PI / 3; return Pt(R, 17 + 5 * FMath::Cos(A), H + 5 * FMath::Sin(A)) - Org; }; for (int32 K = 0; K + 1 < M; ++K) for (int32 I = 0; I < 6; ++I) { const float *A = &S[K * 5], *B = A + 5; const FVector C = (Pt(A, 17, H) + Pt(B, 17, H)) * .5f - Org, a = P(A, I), c = P(B, (I + 1) % 6); Quad(G, a, P(A, (I + 1) % 6), c, P(B, I), (a + c) * .5f - C, Col); }
			for (int32 E = 0; E < 2; ++E) if (E ? bEnd1 : bEnd0) { const float* R = &S[E ? (M - 1) * 5 : 0]; const FVector D = (Pt(&S[(M - 1) * 5], 0, 0) - Pt(&S[0], 0, 0)).GetSafeNormal() * (E ? 1 : -1); Quad(G, P(R, 0), P(R, 1), P(R, 2), P(R, 3), D, Col); Quad(G, P(R, 0), P(R, 3), P(R, 4), P(R, 5), D, Col); } }
	}
	void Fill(UProceduralMeshComponent* P, int32 I, const FGeo& G, bool bCol, UMaterialInterface* M) { if (!G.V.Num()) return; P->CreateMeshSection(I, G.V, G.F, G.N, G.U, G.C, TArray<FProcMeshTangent>(), bCol); P->SetMaterial(I, M); }
	UMaterialInterface* MatOf(const UStaticMeshComponent* C, const TCHAR* N) { const int32 I = C->GetMaterialIndex(N); return C->GetMaterial(FMath::Max(I, 0)); }
}
/** 受损的一块改用程序网格：完好的段照旧，断掉的段留下路面以下的残桩 */
void ASACity::RebuildGuard(int32 Gi)
{ FSASlow Sl(TEXT("护栏重建"));
	FGuard& G = Guards[Gi]; UStaticMeshComponent* C = G.C.Get(); if (!C) return; bool bAny = false; for (uint8 X : G.Bad) bAny |= X > 0; UProceduralMeshComponent* Old = G.P.Get();
	if (bAny)
	{
		UProceduralMeshComponent* P = NewObject<UProceduralMeshComponent>(this); P->bUseAsyncCooking = false; P->SetMobility(EComponentMobility::Movable); P->SetupAttachment(RootComponent); P->SetCollisionProfileName(TEXT("BlockAll")); P->SetWorldLocation(G.At); FGeo A, B; const int32 N = G.Seg.Num();
		for (int32 S = 0; S < N; ++S) { auto Off = [&](int32 K, uint8 Bit) { return K < 0 || K >= N || (G.Bad[K] & Bit); }; if (G.Bad[S] & 2) Curb(A, G.Seg[S], -120, 1, G.At, false, false); else Curb(A, G.Seg[S], -120, 58, G.At, Off(S - 1, 2), Off(S + 1, 2)); if (!(G.Bad[S] & 1)) Tubes(B, G.Seg[S], G.At, Off(S - 1, 1), Off(S + 1, 1)); }
		Fill(P, 0, A, true, MatOf(C, TEXT("Concrete"))); Fill(P, 1, B, true, MatOf(C, TEXT("Metal"))); P->RegisterComponent(); G.P = P;
	}
	C->SetVisibility(!bAny); (G.K.IsValid() ? G.K.Get() : C)->SetCollisionEnabled(bAny ? ECollisionEnabled::NoCollision : ECollisionEnabled::QueryAndPhysics); if (Old) Old->DestroyComponent();
}
/** Bits：1 钢管与立柱，2 混凝土底座 */
void ASACity::BreakGuard(int32 Gi, int32 S, uint8 Bits, USAChassis* By)
{
	FGuard& G = Guards[Gi]; const uint8 New = Bits & ~G.Bad[S]; if (!New) return; G.Bad[S] |= Bits; const TArray<float>& Q = G.Seg[S]; const int32 M = Q.Num() / 5; const float *A = &Q[0], *Z = &Q[(M - 1) * 5]; const float L = FVector::Dist(Pt(A, 0, 0), Pt(Z, 0, 0)) * .01f; UStaticMeshComponent* C = G.C.Get(); if (!C) return;
	for (uint8 Bit : { 1, 2 }) if (New & Bit)
	{
		ASAProp* P = FreeProp(); if (!P) break; const FVector O = (Pt(A, 17, Bit == 1 ? 91 : 29) + Pt(Z, 17, Bit == 1 ? 91 : 29)) * .5f; TArray<TArray<FVector>> H; FBox Bx(ForceInit); FGeo Ge;
		if (Bit == 1) { for (float Hh : { 80.f, 102.f }) { auto& V = H.AddDefaulted_GetRef(); for (const float* R : { A, Z }) for (int32 I = 0; I < 6; ++I) V.Add(Pt(R, 17 + 5 * FMath::Cos(I * PI / 3), Hh + 5 * FMath::Sin(I * PI / 3)) - O); } Tubes(Ge, Q, O, true, true); }
		else { auto& V = H.AddDefaulted_GetRef(); for (int32 K = 0; K < M; K += FMath::Max(1, M - 1)) for (const FVector2D& X : Prof) V.Add(Pt(&Q[K * 5], X.X, FMath::Max(float(X.Y), 4.f)) - O); Curb(Ge, Q, 3, 58, O, true, true); }
		for (const auto& V : H) for (const FVector& X : V) Bx += X; P->WakeHull(H, Bx, FTransform(O), (Bit == 1 ? 18.f : 170.f) * FMath::Max(L, .5f)); P->Pm = NewObject<UProceduralMeshComponent>(P); P->Pm->SetMobility(EComponentMobility::Movable); P->Pm->SetupAttachment(P->Body); P->Pm->SetCollisionEnabled(ECollisionEnabled::NoCollision); P->Pm->RegisterComponent(); Fill(P->Pm, 0, Ge, false, MatOf(C, Bit == 1 ? TEXT("Metal") : TEXT("Concrete"))); P->Free();
		FGroup& N = PropG.AddDefaulted_GetRef(); N.R = { -1, Gi }; N.A = { P }; N.bBroken = true; N.P = O; N.At = GetWorld()->GetTimeSeconds(); ++GuardBroken;
	}
	if (New & 1)   // 这一段上的立柱一起断
	{
		const FVector Dv = Pt(Z, 0, 0) - Pt(A, 0, 0); const FIntPoint K0 = KeyOf((Pt(A, 0, 0) + Pt(Z, 0, 0)) * .5f); TSet<FIntPoint> Done; for (int32 X = -1; X <= 1; ++X) for (int32 Y = -1; Y <= 1; ++Y) if (const auto* Gr = Grid.Find(K0 + FIntPoint(X, Y))) for (const FRef& R : TArray<FRef>(*Gr))
		{
			if (Parts[R.Part].Name != TEXT("F_post") || Hidden.Contains(FIntPoint(R.Part, R.Id))) continue; const FVector D = RefT(R).GetLocation() - Pt(A, 17, 50); const float T = (D | Dv) / Dv.SizeSquared(); if (T < 0 || T >= 1 || (D - Dv * T).SizeSquared() > 60 * 60) continue; if (FGroup* N = WakeProp(R)) SmashProp(*N);
		}
	}
	RebuildGuard(Gi); GuardBad.Add(Gi); if (By) Incident = GetWorld()->GetTimeSeconds();
}

// ---------- 街具刚体 ----------
ASAProp* ASACity::FreeProp()
{
	for (auto& P : Pool2) if (P && !P->bLive) return P; if (Pool2.Num() < 180) { FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; ASAProp* P = GetWorld()->SpawnActor<ASAProp>(ASAProp::StaticClass(), FTransform(FVector(0, 0, -50000)), Sp); Pool2.Add(P); return P; }
	// 名额用尽：先收看不见的，再收最早撞坏的
	int32 Bi = -1; double Bs = -1; const double Now = GetWorld()->GetTimeSeconds(); for (int32 I = 0; I < PropG.Num(); ++I) if (PropG[I].bBroken && PropG[I].A.Num()) { const double S = Now - PropG[I].At + (Seen(PropG[I].A[0]->GetActorLocation(), 100) ? 0 : 1e4); if (S > Bs) { Bs = S; Bi = I; } } if (Bi < 0) return nullptr;
	FGroup& G = PropG[Bi]; ASAProp* P = G.A[0]; for (ASAProp* X : G.A) X->Sleep(); if (G.R.Part >= 0) GoneP.Add(FIntPoint(G.R.Part, G.R.Id), G.P); PropG.RemoveAtSwap(Bi); ++Cleaned; return P;
}
ASACity::FGroup* ASACity::WakeProp(const FRef& R)
{
	for (FGroup& G : PropG) if (G.R.Part == R.Part && G.R.Id == R.Id) return &G; const auto* S = PropOf.Find(R.Part); if (!S) return nullptr; FTransform X = RefT(R); X.SetScale3D(X.GetScale3D().GetAbs()); FGroup N; N.R = R; N.P = X.GetLocation();
	for (const FSAPiece& Pc : (*S)->P) { ASAProp* P = FreeProp(); if (!P) break; FTransform Y = X; Y.SetLocation(X.TransformPosition(Pc.Off)); P->Wake(Pc, Y, (*S)->Kind == 0); P->Break = (*S)->Break; N.A.Add(P); } if (!N.A.Num()) return nullptr; return &PropG[PropG.Add(MoveTemp(N))];
}
/** 真正撞坏：藏起原来的实例，单件各自显示并受重力 */
void ASACity::SmashProp(FGroup& G)
{
	if (G.bBroken) return; G.bBroken = true; G.At = Incident = GetWorld()->GetTimeSeconds(); ++Broken; const FSAPropSpec& S = **PropOf.Find(G.R.Part); const FPart& P = Parts[G.R.Part]; HidePart(G.R, true); const TArray<float> D(&P.D[G.R.Id * 3], 3); const FVector Sg = P.T[G.R.Id].GetScale3D().GetSignVector();
	for (int32 I = 0; I < G.A.Num(); ++I) { const FString& Mn = S.P[I].Mesh; UStaticMesh* M = Mn == P.Name ? P.Mesh.Get() : PieceM.FindRef(Mn).Get(); if (M) G.A[I]->Show(M, D, Sg); G.A[I]->Free(); }
}
void ASACity::Scare(const FRef& R, const FVector& From, const FVector& V)
{
	if (Hidden.Contains(FIntPoint(R.Part, R.Id)) || Dodges.Num() > 40) return; const FPart& P = Parts[R.Part]; const FVector O = RefT(R).GetLocation(); FVector D = V.GetSafeNormal2D(), Sd = FVector::CrossProduct(FVector::UpVector, D); if (D.IsNearlyZero()) { D = (O - From).GetSafeNormal2D(); Sd = D; } if (((O - From) | Sd) < 0) Sd = -Sd;
	FCollisionQueryParams Pm; FHitResult H; FVector B = O; for (const FVector& Way : { Sd, (Sd + D * .7f).GetSafeNormal(), (Sd - D * .7f).GetSafeNormal(), -Sd, D }) { const FVector E = O + Way * FMath::FRandRange(210.f, 330.f); if (GetWorld()->LineTraceSingleByChannel(H, O + FVector(0, 0, 90), E + FVector(0, 0, 90) + Way * 40, ECC_Visibility, Pm)) continue; if (!GetWorld()->LineTraceSingleByChannel(H, E + FVector(0, 0, 60), E - FVector(0, 0, 60), ECC_Visibility, Pm) || H.ImpactNormal.Z < .8f) continue; B = H.ImpactPoint; break; } if (B == O) return;
	int32 St = -1; if (P.Name.StartsWith(TEXT("H_sit"))) { const FString N = FString::Printf(TEXT("H_stand%d"), R.Id % 6); St = Parts.IndexOfByPredicate([&](const FPart& X) { return X.Name == N; }); } UStaticMesh* M = St >= 0 ? Parts[St].Mesh.Get() : P.Mesh.Get();
	UInstancedStaticMeshComponent* C = NewObject<UInstancedStaticMeshComponent>(this); C->SetMobility(EComponentMobility::Movable); C->SetupAttachment(RootComponent); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetStaticMesh(M); C->NumCustomDataFloats = 3; C->SetHasPerInstancePrevTransforms(false); C->RegisterComponent();
	FDodge& Q = Dodges.AddDefaulted_GetRef(); Q.R = R; Q.C = C; Q.A = RefT(R); if (St >= 0) if (GetWorld()->LineTraceSingleByChannel(H, O + FVector(0, 0, 60), O - FVector(0, 0, 60), ECC_Visibility, Pm)) Q.A.SetLocation(H.ImpactPoint); Q.B = FTransform((From - B).GetSafeNormal2D().Rotation(), B, Q.A.GetScale3D()); C->AddInstance(Q.A, true); C->SetCustomData(0, MakeArrayView(&P.D[R.Id * 3], 3), true); HidePart(R, true); Incident = GetWorld()->GetTimeSeconds();
}

void ASACity::Props(float Dt)
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); const APawn* Me = PC ? PC->GetPawn() : nullptr; if (!Me || Dt <= 0 || (!Grid.Num() && !Guards.Num())) return; TArray<FBodyBox, TInlineAllocator<16>> Bd; auto Add = [&](USAChassis* C) { FBodyBox X; X.C = C; X.X = C->GetComponentTransform(); X.V = C->GetComponentVelocity(); X.B = C->CalcBounds(FTransform::Identity).GetBox(); X.M = C->Sim.s.mass; Bd.Add(X); };
	if (USAChassis* C = Cast<USAChassis>(Me->GetRootComponent())) Add(C); for (auto& R : Rigs) if (R && R->bActive && !R->bPark && R->GetVelocity().SizeSquared() > 100 * 100) Add(R->Chassis); for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (X->bNpc) Add(X->Chassis);
	const float H = FMath::Min(Dt, .05f) * 1.5f + .012f; TSet<FIntPoint> Touch;
	for (FBodyBox& A : Bd)
	{
		const float Sp = A.V.Size(); const FVector P = A.X.GetLocation(); const float Rr = 330 + Sp * .35f; const bool bMe = &A == &Bd[0];
		auto Lose = [&](float E, const FVector& Dir) { const float Vn = A.V | Dir; if (Vn <= 0) return; const float W = Vn * .01f, K = FMath::Sqrt(FMath::Max(W * W - 2 * E / A.M, 0.f)) * 100; A.V -= Dir * (Vn - K); A.C->SetPhysicsLinearVelocity(A.C->GetPhysicsLinearVelocity() - Dir * (Vn - K)); };
		// 护栏
		if (Sp > 250) { const FIntPoint K0 = KeyOf(P); for (int32 X = -1; X <= 1; ++X) for (int32 Y = -1; Y <= 1; ++Y) if (const auto* L = GuardGrid.Find(K0 + FIntPoint(X, Y))) for (const FIntPoint& Q : *L)
		{
			FGuard& G = Guards[Q.X]; const uint8 Bad = G.Bad[Q.Y]; if (Bad == 3 || (G.Hard.Num() && G.Hard[Q.Y])) continue; const TArray<float>& S = G.Seg[Q.Y]; const int32 M = S.Num() / 5; const FVector U = Pt(&S[0], 17.5f, 0), W = Pt(&S[(M - 1) * 5], 17.5f, 0), T = (W - U).GetSafeNormal(), N(S[M / 2 * 5 + 2], S[M / 2 * 5 + 3], 0); const float Vn = A.V | N, En = .5f * A.M * Vn * Vn * 1e-4f; if (En < ERail) continue;
			const FTransform Xs(FRotationMatrix::MakeFromXZ(T, FVector::UpVector).ToQuat(), (U + W) * .5f); const float Hl = FVector::Dist(U, W) * .5f; float Gm = 1e9f; for (int32 I = 0; I <= 3; ++I) Gm = FMath::Min(Gm, Gap(A, H * I / 3, Xs, FBox(FVector(-Hl, -17.5f, Bad & 2 ? 75 : 5), FVector(Hl, 17.5f, 107)))); if (Gm > 2) continue;
			const FVector Dir = N * FMath::Sign(Vn); const bool bCurb = !(Bad & 2) && En > ECurb + (Bad & 1 ? 0 : ERail); const uint8 Bits = (Bad & 1 ? 0 : 1) | (bCurb ? 2 : 0); if (!Bits) continue; BreakGuard(Q.X, Q.Y, Bits, A.C); Lose((Bits & 1 ? ERail : 0) + (Bits & 2 ? ECurb : 0), Dir);
		} }
		// 街具与人
		const FVector Fd = A.V * .35f; const FIntPoint K0 = KeyOf(P + Fd * .5f - FVector(Rr)), K1 = KeyOf(P + Fd * .5f + FVector(Rr)); for (int32 X = K0.X; X <= K1.X; ++X) for (int32 Y = K0.Y; Y <= K1.Y; ++Y) if (const auto* L = Grid.Find(FIntPoint(X, Y))) for (int32 Li = 0; Li < L->Num(); ++Li)
		{
			const FRef R = (*L)[Li]; const FIntPoint Rk(R.Part, R.Id); if (Hidden.Contains(Rk)) continue; const FTransform Xf = RefT(R); if (FMath::Abs(Xf.GetLocation().Z - P.Z) > 1500 && Parts[R.Part].Name != TEXT("M_col")) continue; const auto* Sp2 = PropOf.Find(R.Part);
			if (!Sp2) { if (Parts[R.Part].Name[0] != 'H' || Sp < 60) continue; const float Tl = FMath::Clamp(900.f / FMath::Max(Sp, 1.f), .35f, .9f); for (int32 I = 0; I <= 6; ++I) if (Gap(A, Tl * I / 6, Xf, PersonBox) < 25) { Scare(R, P, A.V); break; } continue; }
			const FSAPropSpec& S = **Sp2; if (Parts[R.Part].Name == TEXT("F_post")) continue; float G0 = 1e9f, G1 = 1e9f; for (const FSAPiece& Pc : S.P) for (const FBox& Hb : Pc.HB) { const FBox Bx = Hb.ShiftBy(Pc.Off); for (float T : { 0.f, .1f, .2f, .3f }) G0 = FMath::Min(G0, Gap(A, T, Xf, Bx)); if (S.Kind == 1) for (int32 I = 0; I <= 3; ++I) G1 = FMath::Min(G1, Gap(A, H * I / 3, Xf, Bx)); }
			if (G0 > 20) continue; FGroup* G = WakeProp(R); if (!G) continue; G->Idle = 0; if (S.Kind == 1 && !G->bBroken && G1 < 3 && .5f * A.M * Sp * Sp * 1e-4f > S.Break) { SmashProp(*G); Lose(S.Break, A.V.GetSafeNormal()); if (bMe) UE_LOG(LogTemp, Verbose, TEXT("SA_PROP 撞断 %s"), *Parts[R.Part].Name); }
		}
		// 公交车：路线上的大车也是实心的
		for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar && !Fleets[K].bReal) if (const FSAPropSpec* S = FSAPropSpec::All().Find(Fleets[K].Name)) for (int32 I = 0; I < Fleets[K].T.Num(); ++I) if (!Fleets[K].M[I].bGone && FVector::DistSquared(Fleets[K].T[I].GetLocation(), P) < FMath::Square(1500 + Sp * .5f)) { const FIntPoint Bk(K, I); Touch.Add(Bk); if (!Buses.Contains(Bk)) if (ASAProp* Q = FreeProp()) { Q->Wake(S->P[0], Fleets[K].T[I], false); Q->bMover = true; Q->Mass = FMath::Max(Q->Mass, 9000.f); Buses.Add(Bk, Q); } }
	}
	for (auto It = Buses.CreateIterator(); It; ++It) if (!Touch.Contains(It.Key())) { It.Value()->Sleep(); It.RemoveCurrent(); } else { const FTransform& Tb = Fleets[It.Key().X].T[It.Key().Y]; const FVector Vb = (Tb.GetLocation() - It.Value()->GetActorLocation()) / Dt; It.Value()->Vel = Vb.SizeSquared() < 4000. * 4000. ? Vb : FVector::ZeroVector; It.Value()->Body->SetWorldTransform(Tb); }
	if (static const bool bEv = FParse::Param(FCommandLine::Get(), TEXT("SANpcEv")); bEv) if (const APlayerController* Pc9 = GetWorld()->GetFirstPlayerController(); Pc9 && Pc9->GetPawn()) for (const auto& Q9 : Buses) { const FMover& M9 = Fleets[Q9.Key.X].M[Q9.Key.Y]; const FVector L9 = Fleets[Q9.Key.X].T[Q9.Key.Y].InverseTransformPosition(Pc9->GetPawn()->GetActorLocation()); if (FMath::Abs(L9.X) < 900 && FMath::Abs(L9.Y) < 320) UE_LOG(LogTemp, Display, TEXT("SA_BUS %s 玩家在车前 %.0f 右 %.0f V%.0f Off%.0f Goal%.0f Act%d Obs%d Style%d Mood%d Jam%.1f 余%.0f~%.0f loop%d S%.0f"), *Fleets[Q9.Key.X].Name, L9.X, L9.Y, M9.V, M9.Off, M9.Goal, M9.Act, M9.Obs, M9.Style, M9.Mood, M9.Jam, M9.RL, M9.RR, M9.Loop, M9.S); }
	Reap(Dt); PropTest(Dt);
}

/** 撞没撞、看不看得见、走没走远 */
void ASACity::Reap(float Dt)
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); const FVector P = PC->GetPawn()->GetActorLocation(); const double Now = GetWorld()->GetTimeSeconds(); auto Back = [&](const FVector& X) { const float D = FVector::Dist(X, P); return D > FarBack && (D > 60000 || !Seen(X, 300)); };
	for (int32 I = PropG.Num() - 1; I >= 0; --I)
	{
		FGroup& G = PropG[I]; if (!G.bBroken) { bool bHit = false; for (ASAProp* X : G.A) bHit |= X->bHit; if (bHit) SmashProp(G); else if ((G.Idle += Dt) > 1.f) { for (ASAProp* X : G.A) X->Sleep(); PropG.RemoveAtSwap(I); } continue; }
		bool bSee = false, bNear = false; for (ASAProp* X : G.A) { const FVector L = X->GetActorLocation(); if (L.Z < -300) { X->Sleep(); continue; } bSee |= Seen(L, 150) && FVector::DistSquared(L, P) < FMath::Square(20000.f); bNear |= FVector::DistSquared(L, P) < FMath::Square(900.f); } G.A.RemoveAllSwap([](ASAProp* X) { return !X->bLive; }); G.Unseen = bSee || bNear ? 0 : G.Unseen + Dt;
		if (G.Unseen > 1.5f || !G.A.Num()) { for (ASAProp* X : G.A) X->Sleep(); if (G.R.Part >= 0) GoneP.Add(FIntPoint(G.R.Part, G.R.Id), G.P); PropG.RemoveAtSwap(I); ++Cleaned; }
	}
	for (int32 I = Dodges.Num() - 1; I >= 0; --I)
	{
		FDodge& D = Dodges[I]; UInstancedStaticMeshComponent* C = D.C.Get(); if (D.T < 1 && C) { D.T = FMath::Min(D.T + Dt / .55f, 1.f); const float U = FMath::SmoothStep(0.f, 1.f, D.T); FTransform X; X.SetLocation(FMath::Lerp(D.A.GetLocation(), D.B.GetLocation(), U)); X.SetRotation(FQuat::Slerp(D.A.GetRotation(), D.B.GetRotation(), FMath::Min(U * 2, 1.f))); X.SetScale3D(D.A.GetScale3D()); C->UpdateInstanceTransform(0, X, true, true, true); }
		const FVector L = D.B.GetLocation(); D.Unseen = Seen(L, 150) && FVector::DistSquared(L, P) < FMath::Square(20000.f) ? 0 : D.Unseen + Dt; if (D.Unseen > 1.5f) { if (C) C->DestroyComponent(); GoneP.Add(FIntPoint(D.R.Part, D.R.Id), RefT(D.R).GetLocation()); Dodges.RemoveAtSwap(I); ++Cleaned; }
	}
	if (Now < NextBack) return; NextBack = Now + .5; for (auto It = GoneP.CreateIterator(); It; ++It) if (Back(It.Value())) { HidePart({ It.Key().X, It.Key().Y }, false); It.RemoveCurrent(); ++Restored; }
	for (auto It = GuardBad.CreateIterator(); It; ++It) { FGuard& G = Guards[*It]; if (!Back(G.At)) continue; for (uint8& X : G.Bad) X = 0; RebuildGuard(*It); It.RemoveCurrent(); ++Restored; }
}
FString ASACity::Stats() const { int32 L = 0; for (auto& P : Pool2) L += P && P->bLive; return FString::Printf(TEXT("撞坏街具 %d 护栏段 %d 清理 %d 复原 %d 活动刚体 %d/%d 缺失 %d 受损护栏块 %d 躲开 %d"), Broken, GuardBroken, Cleaned, Restored, L, Pool2.Num(), GoneP.Num(), GuardBad.Num(), Dodges.Num()); }

bool ASACity::TestProp(const FString& Name, const FTransform& X)
{
	const int32 K = Parts.IndexOfByPredicate([&](const FPart& Q) { return Q.Name == Name; }); if (K < 0 || !PropOf.Contains(K)) return false; FPart& P = Parts[K]; const FRef R{ K, P.T.Num() }; const TArray<float> Cd(&P.D[0], 3); P.T.Add(X); P.D.Append(Cd);
	const FBox B = PropOf[K]->Box.TransformBy(X); const FIntPoint A = KeyOf(B.Min), Z = KeyOf(B.Max); for (int32 I = A.X; I <= Z.X; ++I) for (int32 J = A.Y; J <= Z.Y; ++J) Grid.FindOrAdd(FIntPoint(I, J)).Add(R); return true;
}

/** 验收：-SAPropTest[=名称] 逐类街具与护栏各撞几次，再开远、开回，核对清理与复原。带渲染时逐次截图 */
bool ASACity::PropTest(float Dt)
{
	static const bool bOn = FString(FCommandLine::Get()).Contains(TEXT("SAPropTest")); if (!bOn) return false; struct FCase { FString N; FVector At, Dir; float V; int32 G = -1, S = 0; FRef R{ -1, 0 }; }; static TArray<FCase> Q; static int32 I = -1; static float T = 0; static int32 B0 = 0, G0 = 0, Phase = 0; static FVector V0, P0; static float Mv = 0, Mz = 0, Lo = 0; static bool bShot = false;
	ASACar* Car = Cast<ASACar>(GetWorld()->GetFirstPlayerController()->GetPawn()); if (!Car || GetWorld()->GetTimeSeconds() < (FApp::CanEverRender() ? 14 : 2)) return true; USAChassis* Ch = Car->Chassis; FCollisionQueryParams Pm(NAME_None, false, Car); FHitResult H;
	auto Ground = [&](const FVector& P, FVector& O) { if (!GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 80), P - FVector(0, 0, 120), ECC_Visibility, Pm)) return false; O = H.ImpactPoint; return H.ImpactNormal.Z > .97f; };
	if (I < 0)
	{
		I = 0; GetWorld()->GetAuthGameMode()->SetActorTickEnabled(false); Car->bAutoKeys = true; Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; FString Only; FParse::Value(FCommandLine::Get(), TEXT("SAPropTest="), Only); FRandomStream Rn(7);
		for (const TCHAR* N : { TEXT("F_bin"), TEXT("F_table0"), TEXT("F_table1"), TEXT("F_goods"), TEXT("F_bike"), TEXT("F_scoot"), TEXT("F_planter"), TEXT("F_cabinet"), TEXT("F_chevron"), TEXT("F_ad0"), TEXT("F_lamp"), TEXT("F_pole"), TEXT("V_tree1"), TEXT("H_sit1"), TEXT("H_stand2") }) { if (Only.Len() && !Only.Contains(N) && Only != TEXT("all")) continue; const int32 K = Parts.IndexOfByPredicate([&](const FPart& X) { return X.Name == N; }); if (K < 0) continue;
			for (float V : { 15.f, 50.f, 90.f }) { const FVector A(Q.Num() * 6000.f, 0, 80000), O = A + FVector(700, 0, 0); FPart& P = Parts[K]; const FRef Rf{ K, P.T.Num() }; const TArray<float> Cd(&P.D[0], 3); P.T.Add(FTransform(FRotator(0, Rn.FRandRange(0, 360), 0), O)); P.D.Append(Cd); for (int32 X = -1; X <= 1; ++X) for (int32 Y = -1; Y <= 1; ++Y) Grid.FindOrAdd(KeyOf(O) + FIntPoint(X, Y)).Add(Rf); Q.Add({ N, A, FVector(1, 0, 0), V, -1, 0, Rf }); } }
		{ FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; for (int32 X = 0; X < Q.Num(); ++X) { auto* A = GetWorld()->SpawnActor<AStaticMeshActor>(Q[X].At + FVector(1500, 0, -50), FRotator::ZeroRotator, Sp); A->SetMobility(EComponentMobility::Movable); A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); A->SetActorScale3D(FVector(58, 40, 1)); A->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll")); } }
		if (Only.IsEmpty() || Only == TEXT("all") || Only.Contains(TEXT("guard"))) for (float An : { 12.f, 35.f, 90.f }) for (float V : { 25.f, 60.f, 110.f }) for (int32 Try = 0; Try < 300; ++Try) { const int32 G = Rn.RandHelper(Guards.Num()); if (!Guards[G].C.IsValid() || Guards[G].Seg.Num() < 14) continue; const int32 S = Guards[G].Seg.Num() / 2; const TArray<float>& W = Guards[G].Seg[S]; const FVector N2(W[2], W[3], 0), Tn(-W[3], W[2], 0), O(W[0], W[1], W[4]), D = N2 * FMath::Sin(FMath::DegreesToRadians(An)) + Tn * FMath::Cos(FMath::DegreesToRadians(An)); FVector A; if (!Ground(O - D * 520 - N2 * 110, A)) continue; if (GetWorld()->LineTraceTestByChannel(A + FVector(0, 0, 45), O - N2 * 60 + FVector(0, 0, 45), ECC_Visibility, Pm)) continue; Q.Add({ FString::Printf(TEXT("guard%.0f"), An), A, D, V, G, S }); break; }
		UE_LOG(LogTemp, Display, TEXT("SA_PT 用例 %d"), Q.Num()); Phase = 0;
	}
	if (I >= Q.Num())
	{
		if (Phase == 0) { Phase = 1; T = 0; P0 = Q.Num() ? Q[0].At : FVector::ZeroVector; Ch->Repair(); Ch->Teleport(FTransform(P0 + FVector(90000, 90000, 60000))); Ch->SetEnableGravity(false); } T += Dt; Ch->SetPhysicsLinearVelocity(FVector::ZeroVector);
		if (Phase == 1 && T > 4) { UE_LOG(LogTemp, Display, TEXT("SA_PT 开远 4 秒后：%s"), *Stats()); int32 Bad = 0; for (const auto& K : Hidden) { ++Bad; } for (auto& G : Guards) for (uint8 X : G.Bad) Bad += X > 0; for (auto& [Pk, W] : WhereC) for (int32 J = 0; J < W.Num(); ++J) if (auto* C = W[J].Key.Get()) { FTransform X; C->GetInstanceTransform(W[J].Value, X, true); Bad += !X.Equals(Parts[Pk].T[J], .5f);  } UE_LOG(LogTemp, Display, TEXT("SA_PT 未复原 %d"), Bad); FPlatformMisc::RequestExit(false); Phase = 2; }
		return true;
	}
	const FCase& C = Q[I]; if (T == 0) { Ch->Repair(); Ch->Teleport(FTransform(C.Dir.Rotation(), C.At + FVector(0, 0, 6)), C.V * 27.78f); B0 = Broken; G0 = GuardBroken; V0 = C.Dir * C.V * 27.78f; Mv = Mz = 0; Lo = 1e9f; bShot = false; }
	T += Dt; static float Hit = -1; if (T <= Dt) Hit = -1; const bool bGd = C.G >= 0; if (Hit < 0 && (bGd ? GuardBroken > G0 || Ch->Absorbed > 0 : Broken > B0 || Ch->Absorbed > 0)) { Hit = T; } if (Hit >= 0 && T < Hit + .4f) Lo = FMath::Min(Lo, float(Car->GetVelocity() | C.Dir)); for (const FGroup& G : PropG) if (G.bBroken && FVector::Dist(G.P, C.At) < 2500) for (const ASAProp* X : G.A) { Mv = FMath::Max(Mv, float(X->GetVelocity().Size())); Mz = FMath::Max(Mz, float(X->GetActorLocation().Z - C.At.Z)); }
	if (T > .95f && !bShot) { bShot = true; if (FApp::CanEverRender()) FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/prop_%02d_%s_%.0f.png"), I, *C.N, C.V), false, false); }
	if (T > 1.6f) { UE_LOG(LogTemp, Display, TEXT("SA_PT %s %.0f km/h → 撞后 0.4 秒内 %.0f km/h 撞坏 %d 护栏段 %d 碎件最快 %.1f m/s 最高 %.1f m 车凹陷 %d 倾 %.0f°"), *C.N, C.V, Lo * .036f, Broken - B0, GuardBroken - G0, Mv / 100, Mz / 100, Ch->Dents.Num(), Car->GetActorRotation().Roll); T = 0; ++I; if (I % 8 == 0) UE_LOG(LogTemp, Display, TEXT("SA_PT %s"), *Stats()); }
	return true;
}
