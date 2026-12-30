// 车流与行人：沿路线行驶；每个驾驶员有固定性格，遇到极端驾驶按性格避让；接触前换成零件凸包刚体；撞坏后离开视野清理，走远复原
#include "SACity.h"
#include "SACar.h"
#include "SAChassis.h"
#include "SAGarage.h"
#include "SAGhost.h"
#include "SASpots.h"
#include "SAZones.h"
#include "UnrealClient.h"
#include "Misc/Paths.h"
#include "Misc/App.h"
#include "EngineUtils.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace
{
	enum EMood : uint8 { Early, Late, Stomp, Wrong, Blink, Stubborn };   // 提前让、迟疑半拍、急刹、躲错边、闪灯、不让
	enum EStyle : uint8 { Plain, Rough, Drifter, Racer, Slow };            // 驾驶风格：普通、粗鲁、漂移、好胜、龟速
	enum EWalk : uint8 { Halt, Retreat, Aside, Frozen, Unaware };          // 停步、后退、横向闪开、愣住、没注意
	constexpr float FarBack = 26000.f, Fine = 9000.f;                      // 复原距离；只有这个范围内才细算避让
	float Rnd(int32 K, int32 I, uint32 Gen, uint32 Salt) { return FRandomStream(int32(HashCombineFast(HashCombineFast(uint32(K) * 7919u + 13u, uint32(I)), Gen * 131u + Salt))).FRand(); }
	uint8 Pick(float R, std::initializer_list<float> W) { uint8 I = 0; for (float X : W) { if (R < X) return I; R -= X; ++I; } return I - 1; }
	/** 避让性格跟着驾驶风格走：飙车的多半不让，龟速的爱急刹、迟疑，普通人多数会让 */
	uint8 MoodOf(uint8 Style, bool bCar, float R)
	{
		if (!bCar) return Pick(R, { .30f, .20f, .30f, .12f, .08f });
		switch (Style) { case Rough: return Pick(R, { .06f, .04f, .02f, .04f, .22f, .62f }); case Drifter: return Pick(R, { .20f, .12f, .03f, .10f, .20f, .35f }); case Racer: return Pick(R, { .14f, .10f, .06f, .06f, .24f, .40f }); case Slow: return Pick(R, { .30f, .26f, .26f, .12f, .02f, .04f }); default: return Pick(R, { .40f, .16f, .12f, .08f, .08f, .16f }); }
	}
	/** 想开多快（cm/s）：普通 0.85～1.25 倍，粗鲁 75～105 km/h，好胜略快，龟速 18～29 km/h */
	template <class T> float Want(const T& M, float R) { switch (M.Style) { case Rough: return FMath::Max(M.V0 * 1.7f, 2100.f + 800 * R); case Slow: return 500 + 300 * R; case Racer: return M.V0 * (1.1f + .25f * R); case Drifter: return M.V0 * (1.15f + .25f * R); default: return M.V0 * (.85f + .4f * R); } }
	FVector RightOf(const FVector& D) { return FVector::CrossProduct(FVector::UpVector, D).GetSafeNormal(); }
	template <class L> FVector At(const L& P, float X) { const float Len = P.S.Last(); X = FMath::Fmod(X, Len); if (X < 0) X += Len; const int32 J = FMath::Clamp(Algo::LowerBound(P.S, X), 1, P.P.Num() - 1); return FMath::Lerp(P.P[J - 1], P.P[J], (X - P.S[J - 1]) / FMath::Max(P.S[J] - P.S[J - 1], 1.f)); }
	/** 点 P 相对路线：在里程 S 前后 Range 内找最近的一段，给出里程差、横向偏移（右为正）与该处行进方向 */
	template <class L> bool OnLoop(const L& W, float S, const FVector& P, float Range, float& Ds, float& Lat, FVector& Dir)
	{
		const int32 N = W.P.Num() - 1; const float Len = W.S.Last(); const int32 J0 = FMath::Clamp(Algo::LowerBound(W.S, S), 1, N); double Best = 1e18;
		for (int32 Sg = -1; Sg <= 1; Sg += 2) for (int32 K = Sg < 0 ? 1 : 0; K < N; ++K)
		{
			const int32 J = ((J0 - 1 + Sg * K) % N + N) % N + 1; float D = W.S[Sg > 0 ? J - 1 : J] - S; if (D * Sg < 0 && K) D += Sg * Len; if (K && FMath::Abs(D) > FMath::Min(Range, Len * .5f)) break;
			const FVector A = W.P[J - 1], E = W.P[J] - A; const double Q = E.SizeSquared(), T = Q > 1 ? FMath::Clamp(((P - A) | E) / Q, 0., 1.) : 0; const FVector R = P - A - E * T; const double Dd = R.X * R.X + R.Y * R.Y + 4 * R.Z * R.Z; if (Dd >= Best || Q < 1) continue;
			Best = Dd; Dir = E.GetSafeNormal(); Lat = R | RightOf(Dir); Ds = W.S[J - 1] + FMath::Sqrt(Q) * T - S; if (Ds > Len * .5f) Ds -= Len; else if (Ds < -Len * .5f) Ds += Len;
		}
		return Best < 1e17;
	}
	FVector2D Dims(const FString& Id) { if (Id == TEXT("bus")) return FVector2D(542, 132); const int32 I = FSACarSpec::Find(Id == TEXT("taxi") ? TEXT("santana") : Id); return I < 0 ? FVector2D(230, 90) : FVector2D(FSACarSpec::All()[I].L * 50, FSACarSpec::All()[I].W * 50); }
	/** 两个平面朝向盒的分离间距，负数为重叠 */
	float Apart(const FVector& R, const FVector& F, const FVector2D& D, const FVector& G, const FVector2D& E) { const FVector Fr = RightOf(F), Gr = RightOf(G); float O = -1e9f; for (const FVector& A : { F, Fr, G, Gr }) O = FMath::Max(O, float(FMath::Abs(R | A) - D.X * FMath::Abs(F | A) - D.Y * FMath::Abs(Fr | A) - E.X * FMath::Abs(G | A) - E.Y * FMath::Abs(Gr | A))); return O; }
	/** 收回刚体。车流：bGone 为真表示撞坏清理，否则从刚体当前的位置、横移、朝向接着开，不跳变 */
	template <class TF, class TL, class TP> void Retire(ASATraffic* R, TF& Fleets, const TL& Loops, TP& Parked, bool bGone)
	{
		if (R->Kind >= 0)
		{
			auto& F = Fleets[R->Kind]; auto& M = F.M[R->Index]; M.bOut = false; M.Rig = -1; M.bGone = bGone; M.Act = 0; M.Quiet = M.Hold = 0;
			if (bGone) { M.V = M.OffV = 0; F.T[R->Index] = FTransform(FQuat::Identity, FVector(0, 0, -50000), FVector(1e-4)); }
			else { float Ds, Lat; FVector D; const FTransform X = R->GetActorTransform(); const FVector V = R->GetVelocity(); const auto& L = Loops[M.Loop]; if (OnLoop(L, M.S, X.GetLocation(), 2500, Ds, Lat, D)) { M.S = FMath::Fmod(M.S + Ds + L.S.Last(), L.S.Last()); M.Off = Lat; M.V = V | D; M.OffV = V | RightOf(D); M.Yaw = FRotator::NormalizeAxis(X.Rotator().Yaw - (At(L, M.S + 180) - At(L, M.S - 180)).Rotation().Yaw); M.Goal = 0; } F.T[R->Index] = FTransform(X.GetRotation(), X.GetLocation()); }
			F.Prev[R->Index] = F.T[R->Index];
		}
		else Parked[-2 - R->Kind].Out[R->Index] = bGone ? 2 : 0;
		R->Sleep();
	}
	template <class TC, class TF, class TL, class TR, class TP, class TQ> void NpcTest(TC* City, float Dt, TF& Fleets, const TL& Loops, TR& Rigs, TP& Parked, const TQ& Parts);
	double MoveMs = 0, MoveMax = 0; int32 MoveN = 0, Raced = 0, Passed = 0, Ghost = 0; /* 测试：1 玩家只当镜头，2 玩家不触发换刚体 */ int32 NoRig = 0, Wiped = 0, Reborn = 0;
}

/** 驾驶风格由编号固定：粗鲁约 13%、漂移约 5%、好胜约 18%、龟速约 14%，其余普通；公交一律普通 */
void ASACity::Restyle(int32 K, int32 I)
{
	FMover& M = Fleets[K].M[I]; M.Style = Fleets[K].bReal ? (Pick(Rnd(K, I, 0, 7), { .13f, .05f, .18f, .14f, .50f }) + 1) % 5 : 0; M.Lane = M.LaneT = M.Race = M.RaceT = M.Beta = M.SlipA = M.Jam = M.ObsT = 0; M.Side = 0; M.Obs = M.ObsN = 0;
}
void ASACity::SlipSources(const FVector& Near, float R, TArray<FSlip>& Out) const
{
	for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bReal) for (int32 I = 0; I < Fleets[K].M.Num(); ++I)
	{
		const FMover& M = Fleets[K].M[I]; if (M.bGone) continue; const bool bRig = M.bOut && Rigs.IsValidIndex(M.Rig); const FTransform X = bRig ? Rigs[M.Rig]->GetActorTransform() : Fleets[K].T[I]; if (FVector::DistSquared(X.GetLocation(), Near) > R * R) continue;
		FSlip S; S.Id = K * 1000 + I; const sa::Spec& Sp = USAChassis::SpecOf(Fleets[K].Name.Mid(6) == TEXT("taxi") ? TEXT("santana") : Fleets[K].Name.Mid(6));
		if (bRig) { const sa::Vehicle& Vh = Rigs[M.Rig]->Chassis->Sim; S.Slip = 0; for (int32 J = 0; J < 2; ++J) { const sa::Wheel& W = Vh.w[2 + J]; S.P[J] = W.contact ? FVector(W.point.x, W.point.y, W.point.z) * 100 : X.TransformPosition(FVector(Sp.ax[1].x, J ? Sp.ax[1].y : -Sp.ax[1].y, 0) * 100); if (W.contact) S.Slip = FMath::Max(S.Slip, float(FMath::Clamp((FMath::Max(FMath::Abs(W.alpha), FMath::Abs(W.kappa)) - .12) / .35, 0., 1.))); } S.V = Rigs[M.Rig]->GetVelocity(); }
		else { S.Slip = FMath::Clamp((FMath::Abs(M.Beta) - 6) / 16, 0.f, 1.f); const FVector F = FRotator(0, X.Rotator().Yaw - M.Beta, 0).Vector(); S.V = F * M.V; for (int32 J = 0; J < 2; ++J) S.P[J] = X.TransformPosition(FVector(Sp.ax[1].x, J ? Sp.ax[1].y : -Sp.ax[1].y, 0) * 100); }
		if (S.Slip > .05f) Out.Add(S);
	}
	int32 Q = 0; for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (X->bNpc)
	{
		FSlip S; S.Id = 990000 + Q++; if (FVector::DistSquared(X->GetActorLocation(), Near) > R * R) continue; const sa::Vehicle& V = X->Sim(); S.Slip = 0; for (int32 J = 0; J < 2; ++J) { const sa::Wheel& W = V.w[2 + J]; S.P[J] = W.contact ? FVector(W.point.x, W.point.y, W.point.z) * 100 : X->GetActorTransform().TransformPosition(FVector(V.s.ax[1].x, J ? V.s.ax[1].y : -V.s.ax[1].y, 0) * 100); if (W.contact) S.Slip = FMath::Max(S.Slip, float(FMath::Clamp((FMath::Max(FMath::Abs(W.alpha), FMath::Abs(W.kappa)) - .12) / .35, 0., 1.))); } S.V = X->GetVelocity(); if (S.Slip > .05f) Out.Add(S);
	}
}

/** 行人沿闭合路线匀速走；车辆弯前减速、与前车保持车距。玩家 90 m 内的车与行人按性格避让，其余只跟车。镜头远处的每 8 帧更新一次画面。 */
void ASACity::Move(float Dt)
{
	const double Clk = FPlatformTime::Seconds();
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); const FVector Cam = PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraLocation() : FVector::ZeroVector; const bool bAll = MoveFrame++ == 0;
	const APawn* Me = PC ? PC->GetPawn() : nullptr; const FVector MeP = Me ? Me->GetActorLocation() : FVector(1e9), MeV = Me ? Me->GetVelocity() : FVector::ZeroVector, MeF = Me ? Me->GetActorForwardVector() : FVector::XAxisVector;
	const USAChassis* MeC = Me ? Cast<USAChassis>(Me->GetRootComponent()) : nullptr; const FVector2D MeD = MeC ? Dims(MeC->CarId) : FVector2D(230, 90); const float Speed = MeV.Size(), Slip = MeC && Speed > 500 ? FMath::Abs(float(MeC->Sim.beta)) : 0.f; const double Since = GetWorld()->GetTimeSeconds() - Incident;
	const bool bDrift = (Slip > .28f && Speed > 600) || (MeC && Speed > 400 && FMath::Abs(MeC->Sim.yaw) > 1.4), bChaos = Since < 4 && Speed > 500, bRev = (MeV | MeF) < -50;
	TArray<FVector2D, TInlineAllocator<32>> Sz; for (int32 K = 0; K < Fleets.Num(); ++K) { const UStaticMesh* S = FleetC[K]->GetStaticMesh(); Sz.Add(Fleets[K].bReal ? Dims(Fleets[K].Name.Mid(6)) : Fleets[K].bCar && S ? FVector2D(S->GetBounds().BoxExtent) : FVector2D(28, 28)); }
	if (bAll) for (int32 K = 0; K < Fleets.Num(); ++K) for (int32 I = 0; I < Fleets[K].M.Num(); ++I) { FMover& M = Fleets[K].M[I]; if (M.LeadK >= 0) { FMover& L = Fleets[M.LeadK].M[M.LeadI]; L.TailK = K; L.TailI = I; } if (M.V0 <= 0) M.V0 = M.V; Restyle(K, I); M.Mood = MoodOf(M.Style, Fleets[K].bCar, Rnd(K, I, 0, 1)); }
	// 玩家周围的车、停放车、行人：避让时不能往它们身上躲
	struct FNear { FVector P, V, F; FVector2D D; int32 K, I; }; TArray<FNear, TInlineAllocator<128>> Around;
	if (Me && Dt > 0)
	{
		for (int32 K = 0; K < Fleets.Num(); ++K) for (int32 I = 0; I < Fleets[K].M.Num(); ++I) { const FMover& M = Fleets[K].M[I]; const FTransform& X = Fleets[K].T[I]; if (M.bGone || FVector::DistSquared(X.GetLocation(), MeP) > FMath::Square(Fleets[K].bCar ? 20000.f : Fine)) continue; const FVector F = X.GetUnitAxis(EAxis::X), Fv = F.RotateAngleAxis(-M.Beta, FVector::UpVector); Around.Add({ X.GetLocation(), Fv * M.V + RightOf(Fv) * M.OffV, F, Sz[K], K, I }); }
		if (Ghost != 1) Around.Add({ MeP, MeV, MeF, MeD, -9, 0 });
		for (int32 K = 0; K < Parked.Num(); ++K) { const auto& T = Parts[Parked[K].Part].T; for (int32 I = 0; I < T.Num(); ++I) if (Parked[K].Out[I] != 2 && FVector::DistSquared(T[I].GetLocation(), MeP) < FMath::Square(Fine)) Around.Add({ T[I].GetLocation(), FVector::ZeroVector, T[I].GetUnitAxis(EAxis::X), FVector2D(235, 92), -1, I }); }
	}
	// 挡在路上不走的：撞坏的车、玩家换乘后留下的旧车、停车点的车（静止的由 USASpots 给出，换成刚体的不在 Rigs 里）
	struct FObst { FVector P, F; FVector2D D; bool bHit, bStill; }; TArray<FObst, TInlineAllocator<32>> Obst;
	if (Dt > 0)
	{
		for (TActorIterator<ASATraffic> R(GetWorld()); R; ++R) if (R->bActive && (R->bHit || !Rigs.Contains(*R))) Obst.Add({ R->GetActorLocation(), R->GetActorForwardVector(), Dims(R->Chassis->CarId), R->bHit && Rigs.Contains(*R), R->GetVelocity().SizeSquared() < 900 });
		if (const auto* Sp = GetWorld()->GetSubsystem<USASpots>()) Sp->Bodies(MeP, 40000, [&](const FTransform& Q, const FVector2D& Wd) { Obst.Add({ Q.GetLocation(), Q.GetUnitAxis(EAxis::X), Wd, false, true }); });
		if (bGhostStill) Obst.Add({ GhostP, FVector::XAxisVector, FVector2D(26, 26), false, true });   // 撞过的女鬼定在路上：车流像绕停着的车一样绕开
		for (const FObst& O : Obst) if (!O.bHit) Around.Add({ O.P, FVector::ZeroVector, O.F, O.D, -1, -1 });
	}
	// 路线某处左右还有多少余量：横向打墙和护栏，向下探路缘、人行道和坎
	FHitResult Ht; const FCollisionQueryParams Pm(NAME_None, false, Me); auto Name = [&] { const UStaticMeshComponent* C = Cast<UStaticMeshComponent>(Ht.GetComponent()); return C && C->GetStaticMesh() ? SASurfName(C->GetStaticMesh()->GetName()) : FString(); };
	auto Probe = [&](FMover& M, const FLoop& L, float Hw, float Wide = 420)
	{
		M.RL = -Wide; M.RR = Wide; const float F1 = FMath::Max(M.V * .9f, 700.f); for (float Fd : { -200.f, 200.f, F1, F1 * 1.6f, F1 * 2.3f })
		{
			if (Fd > F1 && M.Style != Rough && M.Race <= 0) break;   // 要变道的看得更远
			const FVector P = At(L, M.S + Fd), R = RightOf(At(L, M.S + Fd + 100) - At(L, M.S + Fd - 100));
			for (float Sg : { -1.f, 1.f })
			{
				float Mx = Wide + Hw; if (GetWorld()->LineTraceSingleByChannel(Ht, P + FVector(0, 0, 55), P + FVector(0, 0, 55) + R * Sg * Mx, ECC_Visibility, Pm)) Mx = Ht.Distance - 35;
				float Z = P.Z, Ok = Hw, Px = 0; for (float X = 60; X < Mx + 29; X += 30) { const float Y = FMath::Min(X, Mx); const FVector Q(P + R * Sg * Y); if (!GetWorld()->LineTraceSingleByChannel(Ht, FVector(Q.X, Q.Y, Z + 90), FVector(Q.X, Q.Y, Z - 90), ECC_Visibility, Pm)) break; if (Px > 0 && FMath::Abs(Ht.ImpactPoint.Z - Z) > 7) break; const FString N = Name(); if (N.StartsWith(TEXT("W_side")) || N.StartsWith(TEXT("W_terrain")) || N.StartsWith(TEXT("W_plaza"))) break; Z = Ht.ImpactPoint.Z; Px = Y; Ok = Y; }
				const float Room = FMath::Max(Ok - 20 - Hw, 0.f); if (Sg < 0) M.RL = FMath::Max(M.RL, -Room); else M.RR = FMath::Min(M.RR, Room);
			}
		}
	};
	// 目标横移受余量与旁边的车、行人限制；会车时不越过中线太多
	auto Fit = [&](const FMover& M, int32 K, int32 I, const FTransform& X, float G, bool bPass = false, bool bMe = false)
	{
		G = FMath::Clamp(G, bPass ? M.RL : FMath::Max(M.RL, -170.f), bPass ? M.RR : FMath::Min(M.RR, 230.f)); const FVector F = X.GetUnitAxis(EAxis::X), R = RightOf(F); const float Sg = G > M.Off ? 1.f : -1.f, Mg = M.Off > M.RR + 5 || M.Off < M.RL - 5 ? 8.f : 40.f;   // 路边已经不够宽时，先离开护栏
		for (const FNear& N : Around)
		{
			if ((N.K == K && N.I == I) || (N.K == -9 && !bMe)) continue; const FVector D = N.P - X.GetLocation(); if (FMath::Abs(D.Z) > 350 || D.SizeSquared() > FMath::Square(8000.f)) continue; const float A = D | F, B = D | R; if (B * Sg < 100 || FMath::Abs(B) > 900 || (bPass && A < -Sz[K].X - N.D.X * .8f && (N.V | F) < M.V + 30) || (((M.Act == 4 && M.Obs) || M.ObsN > 4) && N.K >= 0 && (N.V | F) < -60 && A > Sz[K].X + N.D.X + 400 + FMath::Square(float(N.V | F)) / 700)) continue;   // 绕行途中，来得及停的对向车会让，不缩回来
			const float C = FMath::Abs(N.F | F), W = Sz[K].Y + N.D.Y * C + N.D.X * FMath::Sqrt(FMath::Max(1 - C * C, 0.f)) + Mg, Len = Sz[K].X + N.D.X + 200, Va = (N.V | F) - M.V, Vb = N.V | R; bool bHit = false; float Bm = B; for (float T : { 0.f, .5f, 1.f, 1.5f, 2.f, 2.6f }) if (FMath::Abs(A + Va * T) < Len) { bHit = true; Bm = Sg > 0 ? FMath::Min(Bm, B + Vb * T) : FMath::Max(Bm, B + Vb * T); }
			if (!bHit) continue; const float Lim = M.Off + Bm - Sg * W; G = Sg > 0 ? FMath::Min(G, FMath::Max(Lim, FMath::Min(M.Off, 0.f))) : FMath::Max(G, FMath::Min(Lim, FMath::Max(M.Off, 0.f)));
		}
		return G;
	};
	auto Step = [&](FMover& M, float A, float Lim) { const float E = M.Goal - M.Off, Want = FMath::Sign(E) * FMath::Min3(FMath::Sqrt(1.1f * A * FMath::Abs(E)), FMath::Abs(E) * 5, Lim); M.OffV += FMath::Clamp(Want - M.OffV, -A * Dt, A * Dt); M.Off += M.OffV * Dt; };   // 横向加速度有上限，不会突然平移
	// 前方 Dist 内路线最多拐多少度：弯里不起头超车
	auto Turn = [&](const FLoop& L, float S, float Dist) { const float Y0 = (At(L, S + 100) - At(L, S - 100)).Rotation().Yaw; float Mx = 0; for (float X = 300; X <= Dist; X += 300) Mx = FMath::Max(Mx, FMath::Abs(FMath::FindDeltaAngleDegrees(Y0, float((At(L, S + X + 100) - At(L, S + X - 100)).Rotation().Yaw)))); return Mx; };
	TArray<int32, TInlineAllocator<16>> Stray; for (int32 J = 0; J < Around.Num(); ++J) if (Around[J].K >= 0 && Fleets[Around[J].K].bCar) { const FMover& M = Fleets[Around[J].K].M[Around[J].I]; if (((M.Style != Plain || M.Act == 4) && FMath::Abs(M.Off) > 60) || (M.Act == 4 && M.Obs && M.Goal != 0)) Stray.Add(J); }   // 正占着别人车道的
	auto Axle = [](const FVector2D& D) { return D.X > 400 ? 295.f : 180.f; };   // 前后轴压在路线上：公交轴距 5.9 m，用小车的会让车尾在弯里甩到路边
	// 照现在的走法往前预演，车身多远后会扫到停着不动的 O（弯里车头外甩、刚体抄近路都算进去）；扫不到返回 -1
	auto Sweep = [&](const FMover& M, const FLoop& L, const FVector2D& D, const ASATraffic* R, const FVector& O, const FVector& Of, const FVector2D& Od)
	{
		const float Mx = FMath::Clamp(M.V * M.V / 760 + 300, 500.f, 2400.f); FVector P, Fd; float Wb = 250; if (R) { P = R->GetActorLocation(); Fd = R->GetActorForwardVector().GetSafeNormal2D(); Wb = float(R->Chassis->Sim.s.wb()) * 100; } const float Lk = FMath::Clamp(FMath::Abs(M.V) * .5f, 400.f, 1200.f);
		for (float X = 0; X <= Mx; X += 50)
		{
			const float Of9 = M.Off + FMath::Clamp(M.Goal - M.Off, -.3f * X, .3f * X); if (!R) { const float Ha = Axle(D); const FVector A = At(L, M.S + X - Ha), E = At(L, M.S + X + Ha); Fd = (E - A).GetSafeNormal(); P = (A + E) * .5f + RightOf(Fd) * Of9; }
			if ((P - O).SizeSquared() < FMath::Square(D.X + Od.X + 60) && Apart(P - O, Fd, D, Of, Od) < 25) return X;
			if (R) { const FVector T = At(L, M.S + X + Lk) + RightOf(At(L, M.S + X + Lk + 80) - At(L, M.S + X + Lk - 80)) * Of9 - P; const float Lx = T | Fd, Ly = T | RightOf(Fd), St = Lx > 100 ? FMath::Clamp(FMath::Atan(2 * Wb * Ly / (Lx * Lx + Ly * Ly)), -.5f, .5f) : 0; const FVector Ax = P - Fd * Wb * .5f + Fd * 50; Fd = Fd.RotateAngleAxis(FMath::RadiansToDegrees(50 * FMath::Tan(St) / Wb), FVector::UpVector); P = Ax + Fd * Wb * .5f; P.Z = O.Z; }
		}
		return -1.f;
	};
	auto Hit = [&](const FMover& M) { return M.bOut && Rigs.IsValidIndex(M.Rig) && Rigs[M.Rig]->bHit; };

	static int32 Sd0 = -1; if (Sd0 < 0) { Sd0 = 0; FParse::Value(FCommandLine::Get(), TEXT("SANpcSeed="), Sd0); } if (bAll && Sd0) for (FFleet& F : Fleets) for (FMover& M : F.M) { const float Len = Loops[M.Loop].S.Last(); M.S = FMath::Fmod(M.S + Len * FRandomStream(Sd0 * 7919 + M.Loop * 104729).FRand(), Len); }   // 测试：整条路线的车一起错开
	/* 看不见的远处没有超车过程：快车被慢车压住时直接互换前后位置，否则时间一长整条路都排在最慢的车后面，谁也快不起来 */
	if (Dt > 0) for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) for (int32 I = MoveFrame % 20; I < Fleets[K].M.Num(); I += 20)
	{
		FMover& M = Fleets[K].M[I]; if (M.LeadK < 0 || M.TailK < 0) continue; FMover& Ld = Fleets[M.LeadK].M[M.LeadI]; const int32 Lk = M.LeadK, Li = M.LeadI, Tk = M.TailK, Ti = M.TailI, Xk = Ld.LeadK, Xi = Ld.LeadI; if ((Tk == Lk && Ti == Li) || &Ld == &M || Xk < 0) continue;
		auto Free = [&](const FMover& O, int32 Ok, int32 Oi) { const FVector P = Fleets[Ok].T[Oi].GetLocation(); return !O.bOut && !O.bGone && O.Act == 0 && O.Lane == 0 && FMath::Abs(O.Off) < 5 && O.Race <= 0 && FVector::DistSquared(P, MeP) > FMath::Square(30000.f) && FVector::DistSquared(P, Cam) > FMath::Square(30000.f) && !Seen(P, 400); };
		const float Len = Loops[M.Loop].S.Last(); auto Gp = [&](const FMover& A, const FMover& B) { return FMath::Fmod(B.S - A.S + Len, Len); }; if (Gp(M, Ld) > 2600) continue;
		auto Go = [&](const FMover& O, int32 Ok, int32 Oi) { return Fleets[Ok].bReal ? Want(O, Rnd(Ok, Oi, 0, 9)) : O.V0; }; if (Go(M, K, I) < Go(Ld, Lk, Li) + 60 || !Free(M, K, I) || !Free(Ld, Lk, Li)) continue;
		FMover& Tl = Fleets[Tk].M[Ti]; FMover& Xd = Fleets[Xk].M[Xi]; if (Gp(Ld, Xd) < Sz[K].X + Sz[Xk].X + 150 || Gp(Tl, M) < Sz[Lk].X + Sz[Tk].X + 150) continue;
		::Swap(M.S, Ld.S); ::Swap(M.V, Ld.V); Tl.LeadK = Lk; Tl.LeadI = Li; Ld.TailK = Tk; Ld.TailI = Ti; Ld.LeadK = K; Ld.LeadI = I; M.TailK = Lk; M.TailI = Li; M.LeadK = Xk; M.LeadI = Xi; Xd.TailK = K; Xd.TailI = I; M.Beside = Ld.Beside = Tl.Beside = 0; M.bG = Ld.bG = false;
	}
	/* 车身按四个车轮下的实际路面定高度、俯仰、侧倾；只算镜头 150 m 内的，远处沿用路线高度。只认碰撞路面，不会爬到别的车或护栏上 */
	static const bool bGap = FParse::Param(FCommandLine::Get(), TEXT("SANpcGap")); static TMap<TObjectKey<UPrimitiveComponent>, bool> IsRoad; static TArray<float> Gaps[2], Old[2];
	auto Ground = [&](FMover& M, FTransform& X, float A, float B, float Step, bool bBus)
	{
		const FVector P = X.GetLocation(); if (!bGap && FVector::DistSquared(P, Cam) > FMath::Square(15000.f)) { M.bG = false; return; }
		const FVector Fw = X.GetUnitAxis(EAxis::X), Rv = X.GetUnitAxis(EAxis::Y); float H[4]; int32 N = 0; FHitResult Q; FCollisionQueryParams Pq(NAME_None, false, Me);
		for (int32 J = 0; J < 4; ++J)
		{
			const FVector C = P + Fw * (J < 2 ? A : -A) + Rv * (J & 1 ? B : -B); FVector S = C + FVector(0, 0, 130); const FVector E = C - FVector(0, 0, 160); bool bOk = false;
			for (int32 U = 0; U < 3 && !bOk && GetWorld()->LineTraceSingleByChannel(Q, S, E, ECC_Visibility, Pq); ++U)
			{
				UPrimitiveComponent* Cp = Q.GetComponent(); bool* R = IsRoad.Find(Cp); if (!R) { const UStaticMeshComponent* Sm = Cast<UStaticMeshComponent>(Cp); R = &IsRoad.Add(Cp, Sm && Sm->GetStaticMesh() && SASurfName(Sm->GetStaticMesh()->GetName()).StartsWith(TEXT("C_drive"))); }
				if (*R) { H[J] = Q.ImpactPoint.Z - C.Z; bOk = true; } else S = Q.ImpactPoint - FVector(0, 0, 2);
			}
			N += bOk; if (!bOk) break;
		}
		if (N == 4)
		{
			const float Z = (H[0] + H[1] + H[2] + H[3]) / 4, Pt = (H[0] + H[1] - H[2] - H[3]) / (4 * A), Rl = (H[1] + H[3] - H[0] - H[2]) / (4 * B), K9 = M.bG ? 1 - FMath::Exp(-45 * Step) : 1; M.Gz += (Z - M.Gz) * K9; M.Gp += (Pt - M.Gp) * K9; M.Gr += (Rl - M.Gr) * K9; M.bG = true;
			if (bGap && MoveFrame % 5 == 0) { float W0 = 0, W1 = 0; for (int32 J = 0; J < 4; ++J) { W0 = FMath::Max(W0, FMath::Abs(H[J])); W1 = FMath::Max(W1, FMath::Abs(H[J] - M.Gz - (J < 2 ? A : -A) * M.Gp - (J & 1 ? B : -B) * M.Gr)); } Old[bBus].Add(W0); Gaps[bBus].Add(W1); }
		}
		if (M.bG) X = FTransform(FRotationMatrix::MakeFromXY(Fw + FVector(0, 0, M.Gp), Rv + FVector(0, 0, M.Gr)).ToQuat(), P + FVector(0, 0, M.Gz));
	};
	if (bGap && MoveFrame % 600 == 599) for (int32 J = 0; J < 2; ++J) if (Gaps[J].Num() > 50) { TArray<float> X0 = Old[J], X1 = Gaps[J]; X0.Sort(); X1.Sort(); auto Pc = [](const TArray<float>& V, double U) { return V[FMath::Min(int32(V.Num() * U), V.Num() - 1)]; }; int32 N0 = 0, N1 = 0; for (float V : X0) N0 += V > 5; for (float V : X1) N1 += V > 5; UE_LOG(LogTemp, Display, TEXT("SA_GAP %s 样本 %d 最差轮离路面 cm：只按路线 p95 %.1f p99 %.1f 最大 %.1f 超5cm %.2f%% | 四轮定姿 p95 %.1f p99 %.1f 最大 %.1f 超5cm %.2f%% | 车流每帧 %.2f ms"), J ? TEXT("公交") : TEXT("小车"), X0.Num(), Pc(X0, .95), Pc(X0, .99), X0.Last(), 100.f * N0 / X0.Num(), Pc(X1, .95), Pc(X1, .99), X1.Last(), 100.f * N1 / X1.Num(), MoveMs / FMath::Max(MoveN, 1)); }
	if (bGap && MoveFrame % 600 == 599) { double Sm[5] = {}; int32 Nm[5] = {}; for (const FFleet& F : Fleets) if (F.bReal) for (const FMover& M : F.M) if (!M.bGone) { Sm[M.Style] += M.V * .036; ++Nm[M.Style]; } UE_LOG(LogTemp, Display, TEXT("SA_STYLE 第 %.0f 秒 实际平均 km/h：普通 %.0f（%d） 粗鲁 %.0f（%d） 漂移 %.0f（%d） 好胜 %.0f（%d） 龟速 %.0f（%d）"), GetWorld()->GetTimeSeconds(), Sm[0] / Nm[0], Nm[0], Sm[1] / Nm[1], Nm[1], Sm[2] / Nm[2], Nm[2], Sm[3] / Nm[3], Nm[3], Sm[4] / Nm[4], Nm[4]); }
	for (int32 K = 0; K < Fleets.Num(); ++K)
	{
		FFleet& F = Fleets[K]; const float Near = F.bCar ? 60000.f : 20000.f, Half = F.bCar ? Axle(Sz[K]) : 3.f, Hl = Sz[K].X, Hw = Sz[K].Y; const bool bBus = F.bCar && !F.bReal; F.Prev = F.T;
		for (int32 I = 0; I < F.M.Num(); ++I)
		{
			FMover& M = F.M[I]; if (M.bGone) continue; const FLoop& L = Loops[M.Loop]; const float Len = L.S.Last(); ASATraffic* Rg = M.bOut && Rigs.IsValidIndex(M.Rig) ? Rigs[M.Rig].Get() : nullptr; float Ds = 0, Lat = 0; FVector Dir;
			if (Rg)   // 已换成刚体：里程与速度取自刚体实际位置
			{
				const FTransform X = Rg->GetActorTransform(); const FVector V = Rg->GetVelocity(); if (OnLoop(L, M.S, X.GetLocation(), 2500, Ds, Lat, Dir)) { M.S = FMath::Fmod(M.S + Ds + Len, Len); M.V = V | Dir; } F.T[I] = FTransform(X.GetRotation(), X.GetLocation(), FVector(1e-4)); F.Prev[I] = F.T[I];
				if (Rg->bHit) { M.Off = Lat; M.OffV = M.Vt = 0; continue; }
			}
			else if (M.bOut) continue;
			FTransform X = F.T[I]; if (M.Beta != 0) X.SetRotation(X.GetRotation() * FQuat(FVector::UpVector, FMath::DegreesToRadians(-M.Beta))); const FVector To = MeP - X.GetLocation(); const bool bFine = Dt > 0 && To.SizeSquared() < FMath::Square(F.bCar ? Fine : 4500.f) && FMath::Abs(To.Z) < 500;
			if (F.bCar && Dt > 0)
			{
				const bool bImp = M.Style == Plain && !bBus && (M.Lane != 0 || (Rnd(K, I, 0, 11) < .6f && M.LeadK >= 0 && Fleets[M.LeadK].M[M.LeadI].Style == Slow && FMath::Fmod(Fleets[M.LeadK].M[M.LeadI].S - M.S + Len, Len) < 4000));   // 六成普通人不愿跟在龟速车后面，有空就超
				const bool bSty = (M.Style != Plain && M.Style != Slow && !bBus) || bImp; const float Vb0 = L.Vm[FMath::Clamp(Algo::LowerBound(L.S, M.S), 0, L.Vm.Num() - 1)], Bend = M.Style == Slow ? .75f : !bSty ? 1.f : M.Style == Drifter ? 1.3f : M.Style == Rough ? 1.2f : M.Race > 0 ? 1.15f : 1.f;
				const float Cruise = M.Race > 0 ? M.RaceT : bBus ? M.V0 : Want(M, Rnd(K, I, 0, 9)); float Vt = FMath::Min(FMath::Max(Cruise, M.V - 260 * Dt), Vb0 * Bend), Back = 0; const float Wish = Vt; /* 不再追赶时松油门慢下来，不急刹 */ const float Rn = Rnd(K, I, M.Gen, 2);
				const bool bObs = M.Act == 4 && M.Obs; auto Follow = [&](float Gap, float Vl) { Vt = FMath::Min(Vt, Gap <= 0 ? 0.f : FMath::Sqrt(Vl * Vl + 2 * 380.f * Gap)); };
				if (M.Beside && M.LeadK >= 0)
				{
					FMover& Ld = Fleets[M.LeadK].M[M.LeadI]; float D = Ld.S - M.S; if (D < 0) D += Len; if (D > 3500 && D < Len - 3500) M.Beside = 0;
					else if (D >= Len - 3500 && Ld.LeadK >= 0 && M.TailK >= 0) { FMover& Nx = Fleets[Ld.LeadK].M[Ld.LeadI]; FMover& Tl = Fleets[M.TailK].M[M.TailI]; M.Beside = 0; if (&Nx != &M && &Tl != &Ld) { const int32 Lk = M.LeadK, Li = M.LeadI; Tl.LeadK = Lk; Tl.LeadI = Li; Nx.TailK = K; Nx.TailI = I; M.LeadK = Ld.LeadK; M.LeadI = Ld.LeadI; Ld.LeadK = K; Ld.LeadI = I; Ld.TailK = M.TailK; Ld.TailI = M.TailI; M.TailK = Lk; M.TailI = Li; } ++Passed; }
				}
				// 前车：清理掉的跳过；撞坏后横在车道外的慢慢通过；撞坏停在车道里的，在 14~17.5 m 外停住
				for (int32 Lk = M.LeadK, Li = M.LeadI, N = 0; Lk >= 0 && N < 8; ++N)
				{
					const FMover& Ld = Fleets[Lk].M[Li]; if (&Ld == &M) break; float D = Ld.S - M.S; if (D < 0) D += Len; if (D > 6000) break; const bool bWreck = Hit(Ld);
					if (Ld.bGone || (bWreck && (bObs || FMath::Abs(Ld.Off - M.Off) > Hw + 330))) { if (bWreck && Lk == M.LeadK && Li == M.LeadI && D < 3000) M.Beside = 1; if (!Ld.bGone) Vt = FMath::Min(Vt, 500.f); Lk = Ld.LeadK; Li = Ld.LeadI; continue; }
					if (!bWreck && !bBus && FMath::Abs(Ld.Off - M.Off) > Hw + Sz[Lk].Y + 14) { if (Lk == M.LeadK && Li == M.LeadI && D < 3000) M.Beside = 1; Lk = Ld.LeadK; Li = Ld.LeadI; continue; }   // 错开车道并排的不算前车
					const float Gap = D - Hl - Sz[Lk].X, Want = bWreck ? 1430 + 320 * Rn : M.Style == Rough || M.Race > 0 ? 170 : M.Style == Slow ? 650 : 390; Follow(Gap - Want, FMath::Max(Ld.V, 0.f) * (bWreck ? .4f : 1.f)); if ((bWreck || Ld.V < -20) && Gap < Want - (bWreck ? 100 : 0)) Back = FMath::Min(Ld.V, 0.f) - FMath::Clamp((Want - Gap) * .5f, 0.f, 220.f); break;
				}
				// 撞坏的车、玩家的旧车：任何要经过它的车（含公交）先在前面停住；等一会儿它还不走，就看好对向绕过去，不一直堵着
				if (Obst.Num())
				{
					float Lo = 1e9f, Hi = -1e9f, Gn = 1e9f; bool bAny = false, bSide = false, bBlk = false, bMov = false, bWr = false; const FVector Xp = X.GetLocation(), Fw = X.GetUnitAxis(EAxis::X);
					for (const FObst& O : Obst)
					{
						float Aw, Bw; FVector Dw; if (FVector::DistSquared(O.P, Xp) > FMath::Square(6000.f) || FMath::Abs(O.P.Z - Xp.Z) > 400 || !OnLoop(L, M.S, O.P, 6000, Aw, Bw, Dw)) continue; const float Co = FMath::Min(FMath::Abs(O.F | Dw), 1.f), Si = FMath::Sqrt(1 - Co * Co), Ex = O.D.X * Co + O.D.Y * Si, Wo = Hw + O.D.Y * Co + O.D.X * Si, Gw = Aw - Hl - Ex;
						if (Aw < -Hl - Ex - 220) continue; if (FMath::Abs(Bw) < Wo + 15 && Gw < 2500) { bAny = true; Lo = FMath::Min(Lo, Bw - Wo - 50); Hi = FMath::Max(Hi, Bw + Wo + 50); }
						if (bAny && Gw < 60 && FMath::Abs(Bw - M.Off) > Wo - 40) bSide = true; if (O.bStill && F.bCar && (!bObs || Rg) && Aw > -Hl && Gw < 2400)
						{
							const float Sw = Sweep(M, L, Sz[K], Rg, O.P, O.F, O.D); if (Sw >= 0) { Follow(Sw - (bObs ? 70 : 150), 0); bAny = true; const float Ex9 = 50 + FMath::Min(Turn(L, M.S, 1200) * 1.6f, 90.f); Lo = FMath::Min(Lo, Bw - Wo - Ex9); Hi = FMath::Max(Hi, Bw + Wo + Ex9); if (!bObs) { bBlk = true; bWr |= O.bHit; Gn = FMath::Min(Gn, FMath::Max(Sw, Gw)); } }
						}
						if (Aw < 0 || Gw < -200 || FMath::Abs(Bw - M.Off) > Wo + (bObs ? 10 : 25)) continue; Follow(Gw - (bObs ? 80 : 1150), 0); if (bObs) { const float Nd = Wo + 12 - FMath::Abs(Bw - M.Off); Vt = FMath::Min(Vt, FMath::Max((Gw - 90) / FMath::Sqrt(4 * Nd / 260 + .3f), 110.f)); if (FMath::Abs(Bw - M.Goal) < Wo + 5) Follow(Gw - 700, 0); }   /* 来得及错开的速度 */ bBlk = true; bMov |= !O.bStill; bWr |= O.bHit; Gn = FMath::Min(Gn, Gw);
					}
					if (bObs)
					{
						M.Clr = Gn < 1e8f ? Gn + 2 * Hl + 1100 : bAny ? 900 : 400; M.ActT += Dt; Vt = FMath::Min(Vt, 380.f); M.ObsT -= Dt; if (bAny && M.ObsT <= 0 && M.Jam <= 4) { M.ObsT = .25f; Probe(M, L, Hw, 600); const bool bRt = M.Obs == 2; const float G = bRt ? Hi : Lo; M.Goal = bSide ? FMath::Clamp(bRt ? FMath::Max(G, M.Off) : FMath::Min(G, M.Off), M.RL, M.RR) : Fit(M, K, I, X, G, true, true); }   // 正在并排时只许往外，不缩回来
						for (const FNear& N : Around) { if ((N.K == K && N.I == I) || N.K == -1) continue; const FVector Dv = N.P - Xp; const float Aa = Dv | Fw, C = FMath::Min(FMath::Abs(N.F | Fw), 1.f); if (Aa > 100 && Aa < 4000 && FMath::Abs(Dv.Z) < 350 && FMath::Abs(Dv | RightOf(Fw)) < Hw + N.D.Y * C + N.D.X * FMath::Sqrt(1 - C * C) + 8) { Follow(Aa - Hl - N.D.X - 150, FMath::Max(float(N.V | Fw), 0.f)); } }
						if (M.V < 30 || M.Jam > 4) M.Jam += Dt; else M.Jam = 0; if (const bool bHalf = FMath::Abs(M.Off) > 100; M.Jam > 4) { Back = -260; M.Goal = bSide || bHalf ? M.Off : 0; if (bHalf && !bSide && Gn > 150 + 2.5f * FMath::Max(FMath::Abs((M.Obs == 2 ? Hi : Lo) - M.Off), 60.f) && Gn < 1e8f) M.Jam = 0; if (bHalf && M.Jam > 8) M.Jam = 0; }   // 已错开一半只是离得太近：保持横移倒开几米再过   // 绕到一半过不去：退回来再等
						if (!bAny || (!bSide && M.Jam > 4 && FMath::Abs(M.Off) < 20 && Gn > 700) || (!bSide && M.Jam > 14)) { M.Act = 3; M.Goal = 0; M.Obs = 0; M.ObsT = M.Jam = 0; }
					}
					else if (bBlk && !bMov && M.V < 40 && Gn < 2600 && (M.Act == 0 || M.Act == 3))
					{
						if (Gn < 650 && M.ObsT > 2) Back = -200;   // 贴得太近转不出去：先倒一点
						if ((M.ObsT += Dt) > (bWr ? 12 + 5 * Rn : 3 + 3 * Rn))
						{
							Probe(M, L, Hw, 600); M.ObsT -= 1.5f; const float Tm = (Gn + 2 * Hl + 1000) / 350; M.ObsN = FMath::Min(M.ObsN + 1, 20);
							for (int32 U = 0; U < 2 && M.Act != 4; ++U)
							{
								const float G = (FMath::Abs(Hi) < FMath::Abs(Lo)) == (U == 0) ? Hi : Lo; bool bOk = Gn > FMath::Min(150 + 2.5f * FMath::Abs(G - M.Off), 550.f) && FMath::Abs(Fit(M, K, I, X, G, true, true) - G) < 12;
								for (const FNear& N : Around) { float As, Bs; FVector Dr; if (!bOk) break; if ((N.K == K && N.I == I) || FVector::DistSquared(N.P, Xp) > FMath::Square(14000.f) || !OnLoop(L, M.S, N.P, 15000, As, Bs, Dr) || As < 0) continue; const float Vn = N.V | Dr, C = FMath::Min(FMath::Abs(N.F | Dr), 1.f), Wn = Hw + N.D.Y * C + N.D.X * FMath::Sqrt(1 - C * C); if (N.K != -1 && Vn > -100 && As < Gn && FMath::Abs(Bs - M.Off) < Wn) { bOk = false; break; } /* 只有队首能绕 */ if (FMath::Abs(Bs - G) < Wn + 10 && (Vn < -100 ? As < (M.ObsN > 4 && N.K >= 0 ? Vn * Vn / 700 + Gn + 2 * Hl + 1900 : -Vn * Tm + 1500) : As < Gn + 2 * Hl + (M.ObsN > 4 && N.K >= 0 && (N.F | Dr) < -.5f ? 500 : 1200) && Vn < 200)) bOk = false; }
								if (bOk) { M.Act = 4; M.Obs = G == Hi ? 2 : 1; M.ActT = M.Hold = M.ObsT = M.Jam = 0; M.ObsN = 0; M.Lane = 0; M.Goal = G; }
							}
						}
					}
					else if (!bBlk) { M.ObsT = FMath::Max(M.ObsT - Dt, 0.f); M.ObsN = 0; }
				}
				else if (bObs) { M.Act = 3; M.Goal = 0; M.Obs = 0; M.ObsT = M.Jam = 0; }
				bool bBlink = false, bMeet = false; float A = 0, B = 0; M.ProbeT -= Dt; M.Quiet += Dt; FVector Pd;
				const float Vt0 = Vt; bool bOut9 = false;
				if (bFine && Ghost != 1 && Speed > 700 && M.Act != 4)   // 转弯或横穿前看玩家的直行路线：他会先到就在线外等；已经横在路中就赶紧开过去，不停在他面前
				{
					const FVector U = MeV.GetSafeNormal2D(), Ur = RightOf(U); float In = -1, Out9 = 0, Al0 = 1e9f; bool bX = false; for (float X9 = 0; X9 <= 2400; X9 += 100)
					{
						const FVector A9 = At(L, M.S + X9 - 100), E9 = At(L, M.S + X9 + 100), Fd = (E9 - A9).GetSafeNormal2D(), D9 = (A9 + E9) * .5f + RightOf(Fd) * M.Off - MeP; const float Al = D9 | U, Cs = FMath::Min(FMath::Abs(Fd | U), 1.f), Sn = FMath::Sqrt(1 - Cs * Cs);
						if (FMath::Abs(D9 | Ur) < Hw * Cs + Hl * Sn + MeD.Y + 50 && Al > 0 && Al < Speed * 3.2f + 600) { if (In < 0) In = X9; Out9 = X9; Al0 = FMath::Min(Al0, Al - MeD.X - Hl * Cs - Hw * Sn); bX |= Cs < .85f; } else if (In >= 0) break;
					}
					if (bX && In >= 0) { const float Ta = FMath::Max(Al0, 0.f) / Speed, Te = (Out9 + 100) / FMath::Max(M.V, 280.f); if (In < 80) bOut9 = Ta < 3; else if (Ta < Te + (M.Mood == Stubborn || M.Style == Rough ? .3f : M.Mood == Early ? 1.6f : .9f)) Follow(In - 100, 0); }
				}
				if (bFine && Ghost != 1 && OnLoop(L, M.S, MeP, Fine, A, B, Pd))
				{
					B -= M.Off; const FVector Pr = RightOf(Pd); const float Va = MeV | Pd, Vb = MeV | Pr, Co = FMath::Abs(MeF | Pd), Si = FMath::Sqrt(FMath::Max(1 - Co * Co, 0.f)), Wl = MeD.X * Co + MeD.Y * Si, Gap = FMath::Abs(A) - Hl - Wl, W2 = Hw + MeD.Y * Co + MeD.X * Si;
					const float Cl = A > 0 ? M.V - Va : Va - M.V, Tc = Cl > 150 ? FMath::Max(Gap, 0.f) / Cl : 99.f, Bt = B + Vb * FMath::Min(Tc, 1.2f); const bool bHead = A > 0 && Va < -500, bBackAt = A > 0 && Va < -40 && Speed < 1300 && bRev, bHold = bBackAt || Since < 12;
					// 识别极端驾驶：逆行、高速逼近、漂移甩尾、贴身超车、碰撞后乱窜、横在路中
					const bool bWild = Speed > 500 && Tc < (M.Mood == Early ? 4.2f : 2.3f) && FMath::Abs(Bt) < W2 + (bDrift || bChaos ? 200 : 80) && !bBackAt && (bHead || (A < 0 && Cl > 500) || bDrift || bChaos), bBrush = Speed > 500 && Gap < 250 && FMath::Abs(Va - M.V) > 500 && FMath::Abs(B) < W2 + 110, bAcross = A > 0 && Co < .6f && Gap < 2500 && FMath::Abs(B) < W2 + 60 && M.V > 300; const bool bBusy = bSty && (M.Lane != 0 || M.Race > 0), bThreat = (bWild && (!bBusy || bHead)) || (bBrush && !bBusy) || bAcross;
					// 好胜：玩家从侧面同向超过去，就追 8~20 秒；拉开 70 m 或反超 25 m 以上就算了
					if (M.Style == Racer && !Rg)
					{
						if (M.Race > 0) { M.Race -= Dt; M.RaceT = FMath::Clamp(FMath::Max(Va + 450, M.V0 * 1.25f), M.V0, 3300.f); if (A > 7000 || A < -2500 || Va < 200) M.Race = 0; if (M.Race <= 0) { M.Race = 0; M.RaceT = 12; M.Side = 0; } }
						else if ((M.RaceT = FMath::Max(M.RaceT - Dt, 0.f)) <= 0 && Va > 400 && FMath::Abs(B) < 750) { if (A < -80 && A > -4000) M.Side = -1; else if (A > 150 && M.Side == -1) { M.Side = 1; if (Va > M.V + 80 && A < 2500) { M.Race = 8 + 12 * FMath::FRand(); M.RaceT = M.V0 * 1.25f; M.Act = 0; ++Raced; } } }
						else if (FMath::Abs(B) >= 750) M.Side = 0;
					}
					if (bThreat) M.Quiet = 0;
					if (M.Act == 0 && bThreat && M.Wait <= 0) { static const float D0[] = { .12f, .75f, .25f, .25f, .25f, .3f }, D1[] = { .25f, .7f, .35f, .4f, .3f, .3f }; M.Act = 1; M.Wait = D0[M.Mood] + D1[M.Mood] * FMath::FRand(); M.Amp = FMath::FRandRange(.8f, 1.3f); M.ProbeT = 0; }
					else if (M.Act == 1 && (M.Wait -= Dt) <= 0) { M.Act = 2; M.ActT = 0; M.ProbeT = 0; M.Hold = 0; }
					else if (M.Act == 3 && bThreat && M.ActT < 7) { M.Act = 2; M.ProbeT = 0; }
					const float Clear = W2 + 45 + 35 * M.Amp, Away = FMath::Abs(Bt) > 35 ? (Bt > 0 ? -1.f : 1.f) : M.RR > 70 || M.RR > -M.RL ? 1.f : -1.f;   // 正对时优先靠外侧
					if (M.Act == 2)
					{
						M.ActT += Dt; const float Lost = Wrong == M.Mood && !bBus ? .3f + .3f * Rn : 0;   // 躲错边的人这么久后才反应过来
						if (M.ProbeT <= 0)
						{
							M.ProbeT = .2f; Probe(M, L, Hw); const float K0[] = { 1.35f, 1.f, .35f, 1.f, .45f, 0.f }, Need = FMath::Max(Clear - FMath::Abs(Bt), 0.f) * K0[M.Mood] * (bBus ? .7f : 1.f);
							if (bThreat && bHead && M.Mood != Stubborn && M.ActT >= Lost) { const bool bLeft = B > 60; M.Goal = Fit(M, K, I, X, bLeft ? -40.f : FMath::Max(M.Off + Need, 95.f)); }   // 迎面来车先靠右，玩家已在右侧才向左
							else if (M.Mood == Stubborn && bThreat && bHead && Tc < 1.4f && Rn > .85f) { const float N9 = FMath::Max(Clear - FMath::Abs(Bt), 0.f); M.Goal = Fit(M, K, I, X, M.Off + (B > 60 ? -1 : 1) * FMath::Min(N9, 130.f)); }
							else if (bThreat && M.Mood != Stubborn) { const float Sg = M.ActT < Lost ? -Away : Away, G = M.ActT < Lost ? M.Off + Sg * 60 * M.Amp : M.Off + Sg * Need; const float A1 = Fit(M, K, I, X, G); M.Goal = M.ActT >= Lost && FMath::Abs(A1 - M.Off) < Need * .4f && FMath::Abs(Bt) < 60 && M.Mood <= Late ? Fit(M, K, I, X, M.Off - Sg * Need) : A1; }
						}
						if (M.Mood == Stomp || (bBus && M.Mood == Wrong)) Vt = A > 0 ? 0.f : bThreat ? Vt * .75f : Vt; else if (M.ActT < Lost && A > 0) Vt *= .4f; else if (M.Mood != Stubborn && A > 0) Vt *= M.Mood == Late ? .7f : M.Mood == Blink ? .85f : .78f; bBlink = M.Mood == Blink;
						if (M.Quiet > .7f + Rn || M.ActT > 7) { M.Act = 3; M.Goal = 0; }
					}
					// 普通会车：对面来车离得不远不近就先靠边，玩家已在右侧才略向左；“不让”的人不靠
					bMeet = A > -400 && Va < -300 && FMath::Abs(B) < 560 && M.Mood != Stubborn && M.Act != 2 && M.Act != 4 && !bBackAt;
					if (bMeet && M.ProbeT <= 0) { M.ProbeT = .25f; Probe(M, L, Hw); M.Goal = Fit(M, K, I, X, M.Off + B > 60 ? -40.f : 95.f); }
					// 爱让路的人：玩家从后面追近就靠右、松油门放他过去；不让的人照旧占着道
					if (M.Mood == Early && M.Style != Rough && M.Act == 0 && !bMeet && A < 0 && A > -4500 && Va > M.V - 60 && Speed > 600 && FMath::Abs(B) < 260) { bMeet = true; Vt = FMath::Min(Vt, FMath::Max(M.V0 * .65f, 500.f)); if (M.ProbeT <= 0) { M.ProbeT = .25f; Probe(M, L, Hw); M.Goal = Fit(M, K, I, X, 150.f); } }
					// 玩家在前方车道内：平时隔 4 m 多停住；刚撞过或玩家倒着退过来，隔 14~17.5 m，并跟着往后让
					const float Hold = bHold ? 1430 + 320 * Rn + FMath::Clamp(-Va * .8f, 0.f, 500.f) : bSty && M.Style != Drifter && (M.Style == Rough || M.Race > 0) ? 220 : 430, Bl = B + Vb * FMath::Min(FMath::Max(Gap, 0.f) / FMath::Max(M.V - Va, 300.f), 1.f); const bool bClears = M.Act == 2 && !bHead && FMath::Abs(Bt - (M.Goal - M.Off)) > W2 + 10 && Gap > 300, bCharge = M.Mood == Stubborn && bHead && Speed > 800 && Tc > 1.7f;   // 不让道的人最后关头也会踩刹车
					const float Sw = Speed < 300 && F.bCar && A > -Hl && Gap < 2400 && !(M.Act == 4 && !Rg) ? Sweep(M, L, Sz[K], Rg, MeP, MeF, MeD) : -1.f, Ex9 = Sw >= 0 || M.Act == 4 ? FMath::Min(Turn(L, M.S, 1200) * 1.6f, 90.f) : 0.f; if (Sw >= 0) Follow(Sw - (M.Act == 4 ? 70 : 150), 0);
					if (M.Act == 4 && !M.Obs)   // 绕开堵在路中不动的玩家
					{
						M.ActT += Dt; if (M.ProbeT <= 0) { M.ProbeT = .2f; Probe(M, L, Hw); const float Go = B + (M.Goal > M.Off || (M.Goal == M.Off && B < 0) ? W2 + 40 + Ex9 : -W2 - 40 - Ex9); if (A > -Hl) M.Goal = Fit(M, K, I, X, M.Off + Go, true); }
						Vt = FMath::Min(Vt, 380.f); if (FMath::Abs(B) < W2 + 12 && A > 0) Follow(Gap - 120, 0); if (A < -Hl - 350 || M.ActT > 14 || Speed > 300 || FMath::Abs(B) > W2 + 260) { M.Act = 3; M.Goal = M.ActT > 14 ? M.Off : 0; M.Hold = 0; }
					}
					else if (A > 0 && Gap < 6000 && !bCharge && !bClears && (Sw >= 0 || FMath::Min(FMath::Abs(B), FMath::Abs(Bl)) < W2 + (bHold ? 90 : 25)))
					{
						Follow(Gap - Hold, FMath::Max(Va, 0.f)); if (bHold && Gap < Hold - 60 && Speed < 1300) Back = FMath::Min(Back, FMath::Min(Va, 0.f) * 1.05f - FMath::Clamp((Hold - Gap) * .6f, 0.f, 260.f));
						if (M.V < 40 && Speed < 40 && Gap < 2600 && Since > 12) { if ((M.Hold += Dt) > 4 + 5 * Rn && M.Mood != Stomp && M.Act == 0) { Probe(M, L, Hw); for (float Sg : { B > 0 ? -1.f : 1.f, B > 0 ? 1.f : -1.f }) { const float G = M.Off + B + Sg * (W2 + 40 + Ex9); if (M.Act == 0 && FMath::Abs(Fit(M, K, I, X, G, true) - G) < 12) { M.Act = 4; M.Obs = 0; M.ActT = 0; M.Goal = G; } } if (M.Act == 0) M.Hold -= 2; } }
					}
					if (A < 0 && FMath::Abs(B) < W2 + 40) Back = FMath::Max(Back, -FMath::Sqrt(500 * FMath::Max(Gap - 300, 0.f)));   // 玩家在身后，不往他身上倒
				}
				else if (M.Act && M.Act != 3 && !(M.Act == 4 && M.Obs)) { M.Act = 3; M.Goal = 0; }
				if (bOut9) Vt = Vt0;
				if (M.Act == 3 && FMath::Abs(M.Off) > 60 && Obst.Num()) for (const FNear& N : Around)   // 绕完并回时，自己车道里前面有车就跟在它后面并
				{
					float Aa, Bb; FVector Dr; if ((N.K == K && N.I == I) || N.K < 0 || FVector::DistSquared(N.P, X.GetLocation()) > FMath::Square(2500.f) || !OnLoop(L, M.S, N.P, 2600, Aa, Bb, Dr) || Aa < 150 || (N.V | Dr) < -20) continue;
					if (FMath::Abs(Bb) < Hw + N.D.Y + 20) Follow(Aa - Hl - N.D.X - 200, FMath::Max(float(N.V | Dr), 0.f));
				}
				if (M.Act == 0) { M.Wait = FMath::Max(M.Wait - Dt, 0.f); if (!bMeet) M.Goal = 0; }
				if (M.Act == 3 && !bMeet) { if (M.ProbeT <= 0 && FMath::Abs(M.Off) > 15) { M.ProbeT = .25f; M.RL = -420; M.RR = 420; M.Goal = bFine ? Fit(M, K, I, X, 0) : 0; } if (FMath::Abs(M.Off) < 4) { M.Act = 0; M.Wait = 1 + 2 * FMath::FRand(); } }
				if (bSty && !Rg)
				{
					const float Ds2 = To.SizeSquared(); const bool bZone = Ds2 < FMath::Square(10500.f) && FMath::Abs(To.Z) < 500, bPush = (M.Style == Rough || M.Race > 0 || bImp) && bZone && M.Act != 2 && M.Act != 4; M.LaneT -= Dt;
					if (!bZone && M.Race > 0) { M.Race = 0; M.RaceT = 12; }
					auto Wid = [&](const FNear& N) { const float C = FMath::Min(FMath::Abs(N.F | X.GetUnitAxis(EAxis::X)), 1.f); return Hw + N.D.Y * C + N.D.X * FMath::Sqrt(1 - C * C); };
					if (bPush && M.LaneT <= 0)   // 找最近的挡路者，选一侧空得下的位置钻过去
					{
						M.LaneT = .2f; M.ProbeT = .2f; Probe(M, L, Hw); const FVector Fw = X.GetUnitAxis(EAxis::X), Rt = RightOf(Fw); const FNear* Bl = nullptr; float Ba = 4500;
						for (const FNear& N : Around) { if (N.K == K && N.I == I) continue; const FVector Dv = N.P - X.GetLocation(); const float Aa = (Dv | Fw) - Hl - N.D.X; if (FMath::Abs(Dv.Z) > 350 || Aa < -Hl || Aa > Ba || FMath::Abs((Dv | Rt) + M.Off) > Wid(N) + 25 || (N.V | Fw) > Wish - 120 || (N.V | Fw) < -100) continue; Bl = &N; Ba = Aa; }
						if (Bl)
						{
							const float Bb = (Bl->P - X.GetLocation()) | Rt, Wn = Wid(*Bl) + 55, Rel = FMath::Max(Wish - float(Bl->V | Fw), 200.f), Tm = (Ba + 2 * Hl + 2 * Bl->D.X + 400) / Rel + .8f; float Bst = 0; if (Turn(L, M.S, FMath::Clamp(Wish * Tm, 1500.f, 7000.f)) < 14) for (float Sg : { -1.f, 1.f })
							{
								const float G = M.Off + Bb + Sg * Wn; if (FMath::Abs(Fit(M, K, I, X, G, true, true) - G) > 6 || (Bst != 0 && FMath::Abs(G - M.Off) > FMath::Abs(Bst - M.Off))) continue; bool bOk = true;
								for (const FNear& N : Around) { const FVector Dv = N.P - X.GetLocation(); const float Aa = Dv | Fw, Vn = N.V | Fw; if (Aa < 0 && Vn > Wish + 200 && FMath::Abs(Dv.Z) < 400 && -Aa - Hl < (Vn - Wish) * 4 + 300 && FMath::Abs((Dv | Rt) - (G - M.Off)) < Wid(N) + 60) { bOk = false; break; } if (Vn > -100 || Aa < 0 || FMath::Abs(Dv.Z) > 400) continue; const bool bMe = N.K == -9; if (Aa / (Wish - Vn) < Tm * 1.35f + (bMe ? 2.5f : 1.f) && FMath::Abs((Dv | Rt) - (G - M.Off)) < Wid(N) + (bMe ? 160 : 25)) { bOk = false; break; } }   // 对向来车会不会在超完之前撞上
								if (bOk) Bst = G;
							}
							if (Bst != 0) M.Lane = Bst; else if (M.Lane != 0 && FMath::Abs(M.Off) < 60) M.Lane = 0;
						}
						else if (M.Lane != 0 && FMath::Abs(Fit(M, K, I, X, 0, true, true)) < 6) M.Lane = 0;   // 前面空了、旁边也空了才并回来
					}
					else if (!bPush && M.Lane != 0)   // 离玩家远了不再超车：前后都空就并回；前车还在旁边就落到它后面
					{
						bool bClr = true; for (int32 U = 0; U < 2; ++U) { const int32 Ok = U ? M.TailK : M.LeadK; if (Ok < 0) continue; const FMover& O = Fleets[Ok].M[U ? M.TailI : M.LeadI]; float D = FMath::Abs(O.S - M.S); D = FMath::Min(D, Len - D); if (D < 1100) bClr = false; if (!U && D < 1300) Vt = FMath::Min(Vt, FMath::Max(O.V - 250, 0.f)); }
						if (bClr) M.Lane = 0;
					}
					if (M.Lane != 0 && M.Act != 2 && M.Act != 4) { if (M.Act == 3) M.Act = 0; M.Goal = bZone ? Fit(M, K, I, X, M.Lane, true, true) : M.Lane; }
					// 不在自己车道中间时，正前方有谁就跟谁；对向来车快到了就放弃超车，旁边挡着就先落到它后面再并回来
					if ((FMath::Abs(M.Off) > 25 || M.Lane != 0) && !(M.Act == 4 && M.Obs))
					{
						const FVector Fw = X.GetUnitAxis(EAxis::X), Rt = RightOf(Fw); const FNear* Sb = nullptr; float Sa = 0; const bool bThin = bPush && (M.Off > M.RR + 5 || M.Off < M.RL - 5); if (bPush && (M.Lane > M.RR + 5 || M.Lane < M.RL - 5)) M.Lane = 0;   // 前面路窄了，提前让回来
						const bool bBend = Turn(L, M.S, FMath::Clamp(M.V * 2.5f, 1200.f, 3500.f)) > 28; if (bBend) M.Lane = 0;   // 急弯里不并排
						for (const FNear& N : Around)
						{
							if (N.K == K && N.I == I) continue; const bool bMe = N.K == -9; const FVector Dv = N.P - X.GetLocation(); float Aa = Dv | Fw, Bb = Dv | Rt, Vn = N.V | Fw; if (Aa < -900 || Aa > (bMe ? 10000 : 7000) || FMath::Abs(Dv.Z) > 350) continue;
							FVector Dr; float As, Bs; if (Aa > 900 && N.K != -1 && OnLoop(L, M.S, N.P, 10500, As, Bs, Dr) && As > 0) { Aa = As; Bb = Bs - M.Off; Vn = N.V | Dr; }   // 弯路上按路线算前后左右
							const bool bIn = FMath::Abs(Bb) < Wid(N) + 8; if ((!bMe || Ghost == 2) && Aa > 100 && Aa < 6000 && bIn) Follow(Aa - Hl - N.D.X - 150, FMath::Max(Vn, 0.f));
							if (Vn < -100 && Aa > 0 && FMath::Abs(Bb) < Wid(N) + (bMe ? 160 : 25) && Aa - Hl - N.D.X < (M.V - Vn) * (bMe ? 4.5f : 3.4f) && M.Off * M.Lane > 0) { M.Lane = 0; M.LaneT = 1.5f; }
							if (N.K != -1 && Vn > -100 && Aa > -Hl - N.D.X - 150 && Aa < Hl + N.D.X + 420 && Bb * M.Off < 0 && FMath::Abs(Bb) < 500) { Sb = &N; Sa = Aa; }
							if (Vn > 0 && FMath::Abs(Aa) < 900 && Apart(Dv, Fw, Sz[K], N.F, N.D) < 40 && OnLoop(L, M.S, N.P, 1500, As, Bs, Dr) && As > 0) Vt = FMath::Min(Vt, Vn * .8f);   // 弯里并排挤近了，让前面那辆先走
						}
						if (M.Lane == 0 && Sb && (Sa > -150 || bThin || bBend)) Vt = FMath::Min(Vt, FMath::Max(float(Sb->V | Fw) - (bThin || bBend ? 500 : 260), 0.f));
					}
					if (M.Lane == 0 && bZone && M.Act == 0 && !bMeet && FMath::Abs(M.Off) > 15) { M.Goal = Fit(M, K, I, X, 0, true, true); }   // 并回来也要先看旁边
					// 顶在别人车道里动不了：退着并回自己车道
					if (FMath::Abs(M.Off) > (M.Jam > 1 ? 20 : 60) && M.V < 60 && M.Act != 2 && M.Act != 4) M.Jam += Dt; else if (M.Act != 4) M.Jam = 0;
					if (M.Jam > 1 && M.Act != 4) { M.Lane = 0; M.Goal = 0; Back = FMath::Min(Back, -260.f); }
					// 漂移：弯够急、车速够、外侧有空当才甩；侧滑角跟着横向加速度走，出弯收正
					float Bt9 = 0; if (M.Style == Drifter && bZone && M.V > 550 && M.Act != 2 && M.Act != 4)
					{
						const FVector D0 = At(L, M.S + 100) - At(L, M.S - 300), D1 = At(L, M.S + 700) - At(L, M.S + 300); const float Kc = FMath::FindDeltaAngleDegrees(D0.Rotation().Yaw, D1.Rotation().Yaw) / 600, La = M.V * M.V * FMath::DegreesToRadians(FMath::Abs(Kc)); if (La > 200) Bt9 = FMath::Sign(Kc) * FMath::Clamp(10 + (La - 200) * .06f, 0.f, 28.f);
						if (Bt9 != 0) { if (M.ProbeT <= 0) { M.ProbeT = .2f; Probe(M, L, Hw); } float Rm = FMath::Min(M.RR - M.Off, M.Off - M.RL); const FVector Fw = X.GetUnitAxis(EAxis::X), Rt = RightOf(Fw); for (const FNear& N : Around) { if (N.K == K && N.I == I) continue; const FVector Dv = N.P - X.GetLocation(); if (FMath::Abs(Dv.Z) < 350 && FMath::Abs(Dv | Fw) < 3500) Rm = FMath::Min(Rm, FMath::Abs(float(Dv | Rt)) - Wid(N) - 20 > -60 ? FMath::Max(FMath::Abs(float(Dv | Rt)) - Wid(N) - 20, 0.f) : 1e3f); } Bt9 = FMath::Sign(Bt9) * FMath::Min(FMath::Abs(Bt9), FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(Rm / Hl, 0.f, 1.f)))); }
					}
					M.SlipA += ((Bt9 - M.Beta) * 20 - M.SlipA * 9) * Dt; M.Beta += M.SlipA * Dt; if (Bt9 == 0 && FMath::Abs(M.Beta) < .15f && FMath::Abs(M.SlipA) < 1) M.Beta = M.SlipA = 0;
				}
				else if (Rg) { M.Beta = M.SlipA = M.Lane = M.Jam = 0; if (M.Race > 0) { M.Race = 0; M.RaceT = 12; } }
				if (!Rg && FMath::Abs(M.Off) < 60 && Stray.Num() && To.SizeSquared() < FMath::Square(20000.f)) for (const int32 J : Stray)   // 有人占了我这条道，刹车等它回去
				{
					const FNear& N = Around[J]; if (N.K == K && N.I == I) continue; const FVector Dv = N.P - X.GetLocation(); float Aa, Bb; FVector Dr; if (Dv.SizeSquared() > FMath::Square(6000.f) || FMath::Abs(Dv.Z) > 350 || !OnLoop(L, M.S, N.P, 6500, Aa, Bb, Dr) || Aa <= 0) continue;
					if ((N.V | Dr) > 0 && Aa < 900 && Apart(Dv, X.GetUnitAxis(EAxis::X), Sz[K], N.F, N.D) < 40) Vt = FMath::Min(Vt, float(N.V | Dr) * .8f);   // 弯里被并排挤近，落后的一方先松
					if (Aa < 100) continue;
					const float C = FMath::Min(FMath::Abs(N.F | Dr), 1.f); const FMover& Sm = Fleets[N.K].M[N.I]; const bool bGive = Sm.Act == 4 && Sm.Obs && (N.F | Dr) < -.5f; const float Wn = Hw + N.D.Y * C + N.D.X * FMath::Sqrt(1 - C * C) + 8;
					if (FMath::Abs(Bb - M.Off) < Wn || (bGive && FMath::Abs(Bb - (Sm.Goal - Sm.Off) - M.Off) < Wn)) Follow(Aa - Hl - N.D.X - 250 - (bGive ? Sm.Clr : 0), FMath::Max(float(N.V | Dr), 0.f)), Back = bGive && M.V < 60 && Aa - Hl - N.D.X - 250 - Sm.Clr < -100 ? FMath::Min(Back, -220.f) : Back;   // 对面在绕障碍：停远一点，留出它并回去的地方
				}
				// 倒车让路：受身后同路的车限制；后车看到前车在倒会跟着倒
				if (Back < 0 && M.V < 60) { Vt = FMath::Max(Back, -700.f); for (int32 Tk = M.TailK, Ti = M.TailI, N = 0; Tk >= 0 && N < 8; ++N) { const FMover& Tl = Fleets[Tk].M[Ti]; if (&Tl == &M) break; if (Tl.bGone) { Tk = Tl.TailK; Ti = Tl.TailI; continue; } float D = M.S - Tl.S; if (D < 0) D += Len; Vt = FMath::Max(Vt, -FMath::Sqrt(500 * FMath::Max(D - Hl - Sz[Tk].X - 180, 0.f)) + FMath::Min(Tl.V, 0.f)); break; } }
				else if (Back < 0) Vt = 0;
				float& V = Rg ? M.Vt : M.V; V += FMath::Clamp(Vt - V, -(V > 0 ? 780.f : 420.f) * Dt, (V < 0 ? 500.f : M.Race > 0 ? 480.f : M.Style == Rough ? 380.f : 240.f) * Dt); const float Off0 = M.Off, OffV0 = M.OffV; const float Av = FMath::Abs(M.V);
				const float Al[] = { 260.f, 430.f, 300.f, 380.f, 240.f, 360.f }; Step(M, (M.Act == 2 ? Al[M.Mood] : M.Act == 4 ? (bObs ? 260.f : 180.f) : bMeet ? 200.f : M.Lane != 0 || (bSty && M.Style != Drifter) ? 330.f : 130.f) * (bBus ? .6f : 1.f), FMath::Min(M.Act == 2 ? 250.f : M.Act == 4 ? (bObs ? 200.f : 120.f) : bMeet ? 160.f : M.Lane != 0 || (bSty && M.Style != Drifter) ? 230.f : 95.f, (bObs ? .5f : .27f) * Av)); M.OffV = FMath::Clamp(M.OffV, -.55f * Av, .55f * Av);
				if (bSty && !Rg && FMath::Abs(M.OffV) > 1)   // 按现在的横移速度刹住时会蹭到谁，就提前收住，不硬停
				{
					const FVector Fw = X.GetUnitAxis(EAxis::X), Rt = RightOf(Fw); const float Sg = FMath::Sign(M.OffV), Sp = Sg * (M.OffV * M.OffV / 900 + FMath::Abs(M.OffV) * Dt); for (const FNear& N : Around)
					{
						if ((N.K == K && N.I == I) || (N.K == -9 && Ghost == 1)) continue; const FVector Dv = N.P - X.GetLocation(); if (FMath::Abs(Dv.Z) > 300 || Dv.SizeSquared() > FMath::Square(1300.f) || (Dv | Rt) * Sg <= 0) continue;
						const float T9 = FMath::Abs(M.OffV) / 450, G1 = Apart(Dv + (N.V - Fw * M.V) * T9 - Rt * Sp, Fw, Sz[K], N.F, N.D); if (G1 < 18 && G1 < Apart(Dv, Fw, Sz[K], N.F, N.D)) { M.OffV = OffV0 * Sg > 0 ? Sg * FMath::Max(FMath::Abs(OffV0) - 600 * Dt, 0.f) : 0; M.Off = Off0 + M.OffV * Dt; break; }
					}
				}
				if (Av > 60) { const float Yt = FMath::RadiansToDegrees(FMath::Atan(M.OffV / M.V)), Rm = FMath::Min(.22f * Av, 70.f) * Dt; M.Yaw += FMath::Clamp((Yt - M.Yaw) * FMath::Min(7 * Dt, 1.f), -Rm, Rm); }   // 车头跟着横移方向转，停着不原地转
				if (F.bReal) { const uint8 Bk = bBlink ? 3 + (int32(M.ActT * 9) & 1) : V < 60.f || Vt < V - (M.Brk ? 10.f : 45.f); if (Bk != M.Brk) { M.Brk = Bk; const float C = Bk == 3 ? 0.f : Bk ? 2.f : 1.f; F.Col[I * F.CD + 3] = C; if (Rg) Rg->Mesh->SetCustomDataValue(0, 3, C, true); FleetC[K]->SetCustomDataValue(I, 3, C, false); } }
				if (static const bool bTr = FParse::Param(FCommandLine::Get(), TEXT("SANpcTr")); bTr && (Rg || M.Act == 4 || M.ObsT > 0) && To.SizeSquared() < 36e6f && MoveFrame % (Rg ? 6 : 20) == 0) { FString Z; for (const FObst& O : Obst) { float Aw = 0, Bw = 0; FVector Dw; if (FVector::DistSquared(O.P, X.GetLocation()) < 2250000) { const bool bOn = OnLoop(L, M.S, O.P, 6000, Aw, Bw, Dw); Z += FString::Printf(TEXT(" [障 上线%d 前%.0f 右%.0f 直距%.0f 停%d]"), bOn, Aw, Bw, FVector::Dist(O.P, X.GetLocation()), O.bStill); } } UE_LOG(LogTemp, Display, TEXT("SA_TR t%.2f k%d-%d 刚体%d Act%d Obs%d/%d 等%.1f 余%.0f~%.0f V%.0f Vt%.0f/%.0f Off%.0f Goal%.0f 实际偏%.0f Back%.0f Jam%.1f 玩家前%.0f 右%.0f 朝向差%.0f%s"), GetWorld()->GetTimeSeconds(), K, I, Rg != nullptr, M.Act, M.Obs, M.ObsN, M.ObsT, M.RL, M.RR, M.V, Vt, M.Vt, M.Off, M.Goal, Lat, Back, M.Jam, To | X.GetUnitAxis(EAxis::X), To | RightOf(X.GetUnitAxis(EAxis::X)), FMath::FindDeltaAngleDegrees(float((At(L, M.S + 180) - At(L, M.S - 180)).Rotation().Yaw), float(X.Rotator().Yaw)), *Z); }
				if (Rg) { const float Lk = FMath::Clamp(FMath::Abs(M.V) * .5f, 400.f, 1200.f) * (M.Vt < -5 ? -1 : 1); const FVector G = At(L, M.S + Lk); Rg->Follow(G + RightOf(At(L, M.S + Lk + 80) - At(L, M.S + Lk - 80)) * M.Off, M.Vt); continue; }
			}
			else if (!F.bCar && Dt > 0 && (bFine || M.Act || M.Off != 0))   // 行人
			{
				float Vt = M.V0; const FVector Rt = RightOf(X.GetUnitAxis(EAxis::X)), Vn = Speed > 1 ? MeV / Speed : MeF; const FVector R = -To; const float Al = R | Vn; FVector Miss = R - Vn * Al; Miss.Z = 0; const float Ms = Miss.Size(), Wd = MeD.Y + MeD.X * FMath::Sin(FMath::Min(Slip, 1.5f)); const bool bThreat = bFine && Speed > 400 && Al > -100 && Al < Speed * 2.2f + 300 && Ms < Wd + 170;
				M.Quiet = bThreat ? 0 : M.Quiet + Dt; M.ProbeT -= Dt;
				if (M.Act == 0 && bThreat && (M.Wait -= Dt) <= 0) { M.Act = 1; M.Wait = M.Mood == Frozen ? .1f : FMath::FRandRange(.15f, .6f); M.Amp = FMath::FRandRange(.75f, 1.3f); }
				else if (M.Act == 1 && (M.Wait -= Dt) <= 0) { M.Act = 2; M.ActT = 0; M.ProbeT = 0; } else if (M.Act == 3 && bThreat) M.Act = 2;
				if (M.Act == 2)
				{
					M.ActT += Dt; const float Fd = Ms > 1 ? (X.GetUnitAxis(EAxis::X) | Miss) / Ms : 0, Sd = Ms > 1 ? (Rt | Miss) / Ms : 1;
					Vt = M.Mood == Unaware ? M.V0 : M.Mood == Retreat && M.ActT < 1.1f * M.Amp && bThreat ? (Fd > .25f ? 210.f : -165.f) * M.Amp : 0;
					if (M.Mood == Aside && M.ProbeT <= 0 && bThreat) { M.ProbeT = .3f; const float Sg = Sd >= 0 ? 1 : -1; float G = M.Off + Sg * 95 * M.Amp; G = FMath::Clamp(G, -140.f, 140.f); const FVector P = X.GetLocation(); if (GetWorld()->LineTraceSingleByChannel(Ht, P + FVector(0, 0, 60), P + Rt * (G - M.Off + Sg * 35) + FVector(0, 0, 60), ECC_Visibility, Pm)) G = M.Off + Sg * FMath::Max(Ht.Distance - 40, 0.f);
						float Z = P.Z, Ok = M.Off; for (float Y = M.Off + Sg * 12; (G - Y) * Sg > -12; Y += Sg * 12) { const FVector Qp = P + Rt * (Y - M.Off); if (!GetWorld()->LineTraceSingleByChannel(Ht, FVector(Qp.X, Qp.Y, Z + 60), FVector(Qp.X, Qp.Y, Z - 60), ECC_Visibility, Pm) || FMath::Abs(Ht.ImpactPoint.Z - Z) > 7) break; Z = Ht.ImpactPoint.Z; Ok = Y; } M.Goal = Sg > 0 ? FMath::Min(G, Ok) : FMath::Max(G, Ok); }   // 逐步探脚下，遇台阶、花池、路缘就停在边上
					if (M.Quiet > .6f + 1.4f * Rnd(K, I, M.Gen, 3) + (M.Mood == Frozen ? 1.2f : 0)) { M.Act = 3; M.Goal = 0; }
				}
				if (M.Act == 3 && FMath::Abs(M.Off) > 15) Vt = 0;   // 先走回原来的线再往前
				M.V += FMath::Clamp(Vt - M.V, -(M.Mood == Frozen ? 700.f : 420.f) * Dt, 320.f * Dt); Step(M, M.Act == 2 ? 520.f : 160.f, M.Act == 2 ? 185.f * M.Amp : 55.f); if (M.Act == 3 && FMath::Abs(M.Off) < 1.5f && FMath::Abs(M.OffV) < 8) { M.Off = M.OffV = M.Dz = M.DzT = 0; M.Act = 0; M.Wait = 1; }
				if (M.Off != 0) { const FVector P = At(L, M.S), Qp = P + RightOf(At(L, M.S + 3) - At(L, M.S - 3)) * M.Off; const float Z = P.Z + M.Dz; if (GetWorld()->LineTraceSingleByChannel(Ht, FVector(Qp.X, Qp.Y, Z + 60), FVector(Qp.X, Qp.Y, Z - 60), ECC_Visibility, Pm)) M.DzT = Ht.ImpactPoint.Z - P.Z; M.Dz += FMath::Clamp(M.DzT - M.Dz, -250 * Dt, 250 * Dt); }   // 离开原路线后脚下贴着实际地面
			}
			M.S = FMath::Fmod(M.S + M.V * Dt + Len, Len);
			if (!bAll && (I + MoveFrame) % 8 && FVector::DistSquared(F.T[I].GetLocation(), Cam) > Near * Near && FVector::DistSquared(F.T[I].GetLocation(), MeP) > Near * Near) continue;
			const FVector A = At(L, M.S - Half), E = At(L, M.S + Half); FRotator Rt = (E - A).Rotation(); if (!F.bCar) Rt.Pitch = 0; const FVector P = (A + E) * .5f + FRotator(0, Rt.Yaw, 0).RotateVector(FVector(0, M.Off, 0)) + FVector(0, 0, M.Dz); Rt.Yaw += M.Yaw; F.T[I] = FTransform(M.Beta != 0 ? Rt.Quaternion() * FQuat(FVector::UpVector, FMath::DegreesToRadians(M.Beta)) : Rt.Quaternion(), P);   // 侧滑绕路面法线转，四轮不离地
			if (F.bCar) Ground(M, F.T[I], Hl * .55f, Hw * .85f, Dt, bBus);
		}
		FleetC[K]->BatchUpdateInstancesTransforms(0, F.T, F.Prev, true, false, true);
	}
	const double Ms = (FPlatformTime::Seconds() - Clk) * 1000; MoveMs += Ms; MoveMax = FMath::Max(MoveMax, bAll ? 0 : Ms); ++MoveN;
}

/** 空闲刚体；14 个用满时先收回最远且看不见的撞坏车，再收回离开了的完好车 */
ASATraffic* ASACity::FreeRig()
{
	for (auto& R : Rigs) if (R && !R->bActive) return R;
	if (Rigs.Num() < 14) { FActorSpawnParameters P; P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; ASATraffic* A = GetWorld()->SpawnActor<ASATraffic>(ASATraffic::StaticClass(), FTransform(FVector(0, 0, -50000)), P); Rigs.Add(A); return A; }
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); const FVector P = PC && PC->GetPawn() ? PC->GetPawn()->GetActorLocation() : FVector::ZeroVector; ASATraffic* Best = nullptr; float Bd = 1500; for (auto& R : Rigs) { const float D = FVector::Dist(R->GetActorLocation(), P) + (R->bHit ? 1e5f : 0); if (D > Bd && (R->bHit ? D > 101200 && !Seen(R->GetActorLocation(), 300) : R->Kind >= 0)) { Bd = D; Best = R; } }
	if (Best) { Wiped += Best->bHit; Retire(Best, Fleets, Loops, Parked, Best->bHit); } else ++NoRig; return Best;
}

/** 只在 0.3 秒内会接触时才换：平时车流按路线行驶，不占物理开销，也不用整车盒子代替。 */
void ASACity::Swap(float Dt)
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); const APawn* Me = PC ? PC->GetPawn() : nullptr; if (!Me) return; struct FBody { FVector P, V, F; FVector2D D; }; TArray<FBody, TInlineAllocator<16>> Src; const FVector MeP = Me->GetActorLocation(), MeV = Me->GetVelocity(); FVector2D MeD(230, 90); const double Now = GetWorld()->GetTimeSeconds();
	if (const USAChassis* C = Cast<USAChassis>(Me->GetRootComponent())) { MeD = Dims(C->CarId); if (!Ghost) Src.Add({ MeP, MeV, Me->GetActorForwardVector(), MeD }); }
	for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (X->bNpc) Src.Add({ X->GetActorLocation(), X->GetVelocity(), X->GetActorForwardVector(), Dims(X->Chassis->CarId) });   // 对手车与警车
	if (bGhost) Src.Add({ GhostP, FVector::ZeroVector, FVector::XAxisVector, FVector2D(26, 26) });   // 女鬼：快碰到她的车换成刚体，真撞上去
	for (auto& R : Rigs) if (R && R->bActive && R->bHit) Src.Add({ R->GetActorLocation(), R->GetVelocity(), R->GetActorForwardVector(), Dims(R->Chassis->CarId) });   // 停住的撞坏车也算，后车不会穿进去
	auto Near = [&](const FTransform& X, const FVector& V, const FVector2D& D) { const FVector F = X.GetUnitAxis(EAxis::X), P = X.GetLocation(); for (const FBody& S : Src) { const FVector R0 = P - S.P; if (R0.SizeSquared() > FMath::Square(3000.f) || FMath::Abs(R0.Z) > 400) continue; const FVector Rv = V - S.V; for (float T : { 0.f, .1f, .2f, .3f }) if (Apart(R0 + Rv * T, F, D, S.F, S.D) < 12.f) return true; } return false; };
	auto Hide = [](UInstancedStaticMeshComponent* C, int32 I, const FTransform& T, bool bOut) { FTransform X = T; if (bOut) X.SetScale3D(FVector(1e-4)); C->UpdateInstanceTransform(I, X, true, true, true); };
	for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) { FFleet& F = Fleets[K]; const FString Id = F.Id(); const FVector2D D = Dims(Id); for (int32 I = 0; I < F.M.Num(); ++I) { FMover& M = F.M[I]; const FVector Fw = F.T[I].GetUnitAxis(EAxis::X); if (M.bOut || M.bGone || !Near(F.T[I], Fw.RotateAngleAxis(-M.Beta, FVector::UpVector) * M.V, D)) continue; ASATraffic* R = FreeRig(); if (!R) continue; TArray<float> C(&F.Col[I * F.CD], F.CD); if (static const bool bEv = FParse::Param(FCommandLine::Get(), TEXT("SANpcEv")); bEv) { const FVector Q9 = MeP - F.T[I].GetLocation(), R9 = RightOf(Fw); UE_LOG(LogTemp, Display, TEXT("SA_WK t=%.2f k=%d i=%d a=%.0f b=%.0f va=%.0f vb=%.0f v=%.0f v0=%.0f off=%.0f loop=%d goal=%.0f act=%d mood=%d style=%d"), GetWorld()->GetTimeSeconds(), K, I, Q9 | Fw, Q9 | R9, MeV | Fw, MeV | R9, M.V, M.V0, M.Off, M.Loop, M.Goal, M.Act, M.Mood, M.Style); } R->Kind = K; R->Index = I; R->Wake(Id, !F.bReal && BusD ? BusD.Get() : FleetC[K]->GetStaticMesh().Get(), F.T[I], M.V, C, false); if (FMath::Abs(M.Beta) > 1) R->Chassis->SetPhysicsLinearVelocity(Fw.RotateAngleAxis(-M.Beta, FVector::UpVector) * M.V); M.bOut = true; M.Vt = M.V; M.Beta = M.SlipA = 0; M.Rig = int8(Rigs.IndexOfByKey(R)); F.T[I].SetScale3D(FVector(1e-4)); F.Prev[I] = F.T[I]; } }
	for (int32 K = 0; K < Parked.Num(); ++K) { FParked& Q = Parked[K]; const FPart& P = Parts[Q.Part]; const FString Id = P.Name.Mid(6); const FVector2D D = Dims(Id); for (int32 I = 0; I < P.T.Num(); ++I) { if (Q.Out[I] || !Near(P.T[I], FVector::ZeroVector, D)) continue; ASATraffic* R = FreeRig(); if (!R) continue; TArray<float> C(&P.D[I * 3], 3); R->Kind = -2 - K; R->Index = I; R->Wake(Id, P.Mesh, P.T[I], 0, C, true); Q.Out[I] = 1; Hide(Q.C.Get(), I, P.T[I], true); } }
	for (auto& R : Rigs) if (R && R->bActive)
	{
		const FVector P = R->GetActorLocation(), Fw = R->GetActorForwardVector(); const float Far = FVector::Dist(P, MeP); const double Age = Now - R->BornAt;
		if (!R->bHit)   // 没碰上：离开后还给车流或停车位
		{
			if (Age <= 1.5) continue;
			if (R->Kind >= 0) { const FMover& M = Fleets[R->Kind].M[R->Index]; const FVector Rd = At(Loops[M.Loop], M.S + 180) - At(Loops[M.Loop], M.S - 180); if (Far > 1400 && (Far > 6000 || (Rd.GetSafeNormal2D() | Fw) > .97)) Retire(R, Fleets, Loops, Parked, false); }
			else if (Far > 1200) { const FParked& Q = Parked[-2 - R->Kind]; Hide(Q.C.Get(), R->Index, Parts[Q.Part].T[R->Index], false); Retire(R, Fleets, Loops, Parked, false); }
			continue;
		}
		if (Far < 4000) Incident = FMath::Max(Incident, R->HitAt);
		// 撞坏的：离开视野 1.5 秒且 25 m 外就清理，不再显示
		R->Unseen = Far < 40000 && Seen(P, 300) ? 0 : R->Unseen + Dt; if ((R->Unseen > 1.5f && Far > 2500) || P.Z < -3000 || (R->Chassis->Hp <= 0 && Now - R->Chassis->DeadAt > 4)) { ++Wiped;   /* 血量清零的 4 秒后清走，之后按车流规则在附近看不见的地方重新上路 */ Retire(R, Fleets, Loops, Parked, true); continue; }
		// 还能开的：停稳后从玩家身边让开几米；玩家逼近就多让一点，只朝远离玩家的方向走，之后停住不跟
		const FVector D = MeP - P; const float A = D | Fw; float Sg = A > 0 ? -1.f : 1.f; const float Cl = (MeV | Fw) * Sg; const bool bJam = Now - R->HitAt > 8; /* 顶在一起很久了：再破也拖着挪开，一头不通就走另一头 */ const FVector2D Rd = Dims(R->Chassis->CarId); const float Gap = Apart(D, Fw, Rd, Me->GetActorForwardVector(), MeD); R->Esc = 0;
		if (!R->bPark && Now - R->HitAt > .9 && R->Moved < 2600 && (bJam || R->Chassis->Absorbed < 45e3f) && R->Chassis->Hp > 0 && R->GetActorUpVector().Z > .75 && FMath::Abs(D | RightOf(Fw)) < (bJam ? 450 : 330) && Gap < (Cl > 60 ? 1500 : 550))
		{
			FHitResult H; FCollisionQueryParams Pm(NAME_None, false, R); Pm.AddIgnoredActor(Me); bool bFree = false; for (int32 U = 0; U < (bJam ? 2 : 1) && !bFree; ++U)
			{
			if (U) Sg = -Sg; bFree = !GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 60), P + FVector(0, 0, 60) + Fw * Sg * (Rd.X + 380), ECC_Visibility, Pm);
			auto Block = [&](const FVector& Q) { const FVector E = Q - P; if (FMath::Abs(E.Z) < 300 && FMath::Abs(E | RightOf(Fw)) < 230 && (E | Fw) * Sg > 0 && (E | Fw) * Sg < Rd.X + 650) bFree = false; };
			for (const FFleet& F : Fleets) if (F.bCar) for (int32 I = 0; I < F.T.Num(); ++I) if (!F.M[I].bGone && (F.T[I].GetLocation() - P).SizeSquared() > 100) Block(F.T[I].GetLocation()); for (const FParked& Q : Parked) for (int32 I = 0; I < Q.Out.Num(); ++I) if (Q.Out[I] != 2) Block(Parts[Q.Part].T[I].GetLocation());
			if (const auto* Sp = GetWorld()->GetSubsystem<USASpots>()) Sp->Bodies(P, 1500, [&](const FTransform& Q, const FVector2D&) { Block(Q.GetLocation()); }); for (TActorIterator<ASATraffic> Q(GetWorld()); Q; ++Q) if (Q->bActive && *Q != R && !Rigs.Contains(*Q)) Block(Q->GetActorLocation());
			}
			if (bFree) { R->Esc = Sg * (Cl > 60 ? FMath::Min(Cl + 200, 650.f) : 220.f); R->Moved += FMath::Abs(R->GetVelocity() | Fw) * Dt; }
		}
	}
	// 复原：玩家走远、位置不在画面里、前后有空当。车流回到路线按原速走，驾驶员换一个；停放车回原位
	if (MoveFrame % 30 == 0)
	{
		for (int32 K = 0; K < Fleets.Num(); ++K) for (int32 I = 0; I < Fleets[K].M.Num(); ++I)
		{
			FMover& M = Fleets[K].M[I]; if (!M.bGone) continue; const FLoop& L = Loops[M.Loop]; const FVector P = At(L, M.S); if (FVector::DistSquared(P, MeP) < FMath::Square(FarBack) || Seen(P, 400) || (QuietR > 0 && FVector::DistSquared(P, QuietP) < QuietR * QuietR)) continue; const float Len = L.S.Last(); bool bRoom = true;
			for (const FFleet& F : Fleets) if (F.bCar && bRoom) for (const FMover& O : F.M) if (&O != &M && O.Loop == M.Loop && !O.bGone) { const float D = FMath::Abs(O.S - M.S); if (FMath::Min(D, Len - D) < 1800) { bRoom = false; break; } }
			if (!bRoom) { M.S = FMath::Fmod(M.S + 900, Len); continue; }
			const float S = M.S; ++M.Gen; M.bGone = false; M.V = FMath::Min(M.V0, L.Vm[FMath::Clamp(Algo::LowerBound(L.S, S), 0, L.Vm.Num() - 1)]); M.Off = M.OffV = M.Yaw = M.Goal = M.Wait = M.Hold = M.Dz = M.Gz = M.Gp = M.Gr = 0; M.bG = false; M.Act = 0; Restyle(K, I); M.Mood = MoodOf(M.Style, true, Rnd(K, I, M.Gen, 1));
			{   // 不在的时候别的车已经开过去了：按现在的位置重新排进前后次序
				if (M.LeadK >= 0 && M.TailK >= 0) { FMover& L0 = Fleets[M.LeadK].M[M.LeadI]; FMover& T0 = Fleets[M.TailK].M[M.TailI]; T0.LeadK = M.LeadK; T0.LeadI = M.LeadI; L0.TailK = M.TailK; L0.TailI = M.TailI; }
				float Bd = 1e18f; int32 Lk = -1, Li = -1; for (int32 A9 = 0; A9 < Fleets.Num(); ++A9) if (Fleets[A9].bCar) for (int32 B9 = 0; B9 < Fleets[A9].M.Num(); ++B9) { const FMover& O = Fleets[A9].M[B9]; if (&O == &M || O.Loop != M.Loop) continue; float D9 = O.S - M.S; if (D9 < 0) D9 += Len; if (D9 < Bd) { Bd = D9; Lk = A9; Li = B9; } }
				if (Lk >= 0) { FMover& O = Fleets[Lk].M[Li]; if (O.TailK >= 0) { M.TailK = O.TailK; M.TailI = O.TailI; FMover& T9 = Fleets[O.TailK].M[O.TailI]; T9.LeadK = K; T9.LeadI = I; T9.Beside = 0; } M.LeadK = Lk; M.LeadI = Li; O.TailK = K; O.TailI = I; M.Beside = 0; }
			}
			const FVector A = At(L, S - 180), E = At(L, S + 180); Fleets[K].T[I] = Fleets[K].Prev[I] = FTransform((E - A).Rotation(), (A + E) * .5f); ++Reborn;
		}
		for (FParked& Q : Parked) for (int32 I = 0; I < Q.Out.Num(); ++I) if (Q.Out[I] == 2) { const FTransform& T = Parts[Q.Part].T[I]; if (FVector::DistSquared(T.GetLocation(), MeP) > FMath::Square(FarBack) && !Seen(T.GetLocation(), 400)) { Q.Out[I] = 0; Hide(Q.C.Get(), I, T, false); ++Reborn; } }
	}
	static const bool bTest = FCString::Stristr(FCommandLine::Get(), TEXT("-SANpcTest")) != nullptr; if (bTest) NpcTest(this, Dt, Fleets, Loops, Rigs, Parked, Parts);
}

ASATraffic::ASATraffic()
{
	PrimaryActorTick.bCanEverTick = true; bAsyncPhysicsTickEnabled = true; Chassis = CreateDefaultSubobject<USAChassis>(TEXT("Chassis")); RootComponent = Chassis; Mesh = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("Mesh")); Mesh->SetupAttachment(Chassis); Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision); Mesh->SetMobility(EComponentMobility::Movable); Chassis->BodyInstance.bSimulatePhysics = false; Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
}
void ASATraffic::BeginPlay() { Super::BeginPlay(); Chassis->OnComponentHit.AddDynamic(this, &ASATraffic::OnHit); SetActorHiddenInGame(true); }
void ASATraffic::OnHit(UPrimitiveComponent*, AActor* O, UPrimitiveComponent* C, FVector N, const FHitResult& H)
{
	const USAChassis* Q = Cast<USAChassis>(C); static const bool bEv = FParse::Param(FCommandLine::Get(), TEXT("SANpcEv")); if (bEv) if (const APawn* Pw = Cast<APawn>(O); Pw && Q && C != Chassis) { static double Lt = -9; const double Nw = GetWorld()->GetTimeSeconds(); if (Nw - Lt > .05) { Lt = Nw; const FVector D = Pw->GetActorLocation() - GetActorLocation(), Fa = GetActorForwardVector(), Fb = Pw->GetActorForwardVector(); UE_LOG(LogTemp, Display, TEXT("SA_EV t=%.2f k=%d i=%d hit=%d vn=%.0f vp=%.0f dot=%.2f nx=%.0f ny=%.0f px=%.0f py=%.0f x=%.0f y=%.0f z=%.0f"), Nw, Kind, Index, bHit, (Chassis->PreV | Fa) * .036, (Q->PreV | Fb) * .036, Fa | Fb, D | Fa, D | GetActorRightVector(), -(D | Fb), -(D | Pw->GetActorRightVector()), Pw->GetActorLocation().X, Pw->GetActorLocation().Y, Pw->GetActorLocation().Z); } }
	if (!bHit && (Q || FMath::Abs(H.ImpactNormal.Z) < .6f)) { bHit = true; HitAt = GetWorld()->GetTimeSeconds(); }
	ASAGhost* Gh = Cast<ASAGhost>(H.GetActor()); if (Gh && (Gh->bSpent || ASAGhost::Slow(Chassis->PreV))) { Gh->Touch += Gh->bSpent; return; } const FVector V0 = Chassis->PreV;   // 女鬼：与玩家同一规则
	Chassis->Hit(N, H, Q ? Q->PreV : FVector::ZeroVector, !Q, Q ? Q->Sim.s.mass : 1e9f); if (Gh) Gh->Struck(*Chassis, false, V0, N, H);
}
void ASATraffic::Wake(const FString& Id, UStaticMesh* M, const FTransform& T, float Speed, const TArray<float>& Data, bool bParked)
{
	bActive = true; bHit = false; bPark = bParked; BornAt = GetWorld()->GetTimeSeconds(); Shown = 0; TgtV = Speed; Tgt = T.TransformPosition(FVector(800, 0, 0)); Unseen = Esc = Moved = 0; Chassis->SetSimulatePhysics(false); Chassis->SetWorldTransform(FTransform(T.GetRotation(), T.GetLocation()), false, nullptr, ETeleportType::ResetPhysics); Chassis->BodyInstance.bSimulatePhysics = true; Chassis->Setup(Id == TEXT("taxi") ? TEXT("santana") : Id, {}); Chassis->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Chassis->SetSimulatePhysics(true); Chassis->Teleport(FTransform(T.GetRotation(), T.GetLocation() + FVector(0, 0, 1)), Speed); Chassis->Sim.mode = sa::Mode::Stable;
	Mesh->ClearInstances(); Mesh->SetStaticMesh(M); Mesh->EmptyOverrideMaterials(); Mesh->NumCustomDataFloats = Data.Num(); Mesh->SetEvaluateWorldPositionOffset(false); Mesh->AddInstance(FTransform::Identity); Mesh->SetCustomData(0, Data, true); Mids.Reset(); SetActorHiddenInGame(false);
}
/** 回收：连同动态材质、凹陷、实例一起释放 */
void ASATraffic::Sleep()
{
	bActive = bHit = false; Chassis->SetSimulatePhysics(false); Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision); SetActorHiddenInGame(true); SetActorLocation(FVector(0, 0, -50000)); Chassis->Dents.Empty(); Chassis->Energy.Empty(); Chassis->LastParts.Empty(); Mids.Empty(); Mesh->EmptyOverrideMaterials(); Mesh->SetEvaluateWorldPositionOffset(false); Mesh->ClearInstances(); Shown = 0;
}
void ASATraffic::Pedal(float Want)
{
	auto& C = Chassis->Cmd; const float V = Chassis->Sim.vx; const bool bR = Chassis->Sim.gear < 0; C.KeyThrottle = C.KeyBrake = 0; C.bHand = false;   // 倒挡时刹车键是油门、油门键是刹车，与玩家车相同
	if (FMath::Abs(Want) < .3f) { if (V > .6f) C.KeyBrake = FMath::Clamp(V * .3f, .2f, .8f); else if (V < -.6f && bR) C.KeyThrottle = .5f; else C.bHand = true; }
	else if (Want > 0) { if (V < -.4f) C.KeyThrottle = .5f; else { const float E = Want - V; C.KeyThrottle = E > -.3f || bR ? FMath::Clamp(E * .25f, .06f, .6f) : 0; C.KeyBrake = bR || V < .7f ? 0 : FMath::Clamp(-E * .2f, 0.f, .8f); } }
	else if (!bR && V > .5f) C.KeyBrake = .6f;
	else if (V < Want - .5f) C.KeyThrottle = .3f; else C.KeyBrake = FMath::Clamp((V - Want) * .3f + .1f, .12f, .95f);
}
void ASATraffic::AsyncPhysicsTickActor(float Dt, float T)
{
	Super::AsyncPhysicsTickActor(Dt, T); if (!bActive) return; auto& C = Chassis->Cmd; C.bDirect = true; const sa::Vehicle& S = Chassis->Sim; const float V = S.vx; C.bHand = false;
	if (bPark) { C.KeyThrottle = C.KeyBrake = 0; C.bHand = true; C.Steer = 0; }
	else if (bHit) { const bool bReact = GetWorld()->GetTimeSeconds() - HitAt > .35; if (Esc != 0) Pedal(Esc * .01f); else { C.KeyThrottle = bReact && V < -1 && S.gear < 0 ? .5f : 0; C.KeyBrake = bReact && V > 1 ? .75f : 0; C.bHand = bReact && FMath::Abs(V) < 1.f; } C.Steer = Esc != 0 ? 0.f : FMath::Clamp(float(S.frontDir), -.45f, .45f); }
	else { const FVector L = Chassis->GetComponentTransform().InverseTransformPosition(Tgt) * .01f; C.Steer = FMath::Abs(L.X) > 1 ? FMath::Clamp(float(FMath::Atan(2 * S.s.wb() * L.Y / L.SizeSquared2D())), -.5f, .5f) : 0; Pedal(TgtV * .01f); }
	Chassis->Step(Dt);
}
void ASATraffic::Tick(float Dt)
{
	Super::Tick(Dt); if (!bActive || Chassis->Dents.Num() == 0) return; int32 H = Chassis->Dents.Num() * 1000; for (const FSADent& D : Chassis->Dents) H += FMath::RoundToInt(D.D.Size() * 10); if (H == Shown) return; Shown = H;
	if (!Mids.Num()) { for (int32 I = 0; I < Mesh->GetNumMaterials(); ++I) if (UMaterialInterface* M = Mesh->GetMaterial(I)) { UMaterialInstanceDynamic* D = UMaterialInstanceDynamic::Create(M, this); Mesh->SetMaterial(I, D); Mids.Add(D); } Mesh->SetEvaluateWorldPositionOffset(true); } for (UMaterialInstanceDynamic* M : Mids) USAChassis::PushDents(M, Chassis->Dents);
}


/** 车流验收：-SANpcTest（配合 -SAAuto=0）。依次测追尾后倒车、极端驾驶、撞坏清理与复原、行人，输出 SA_NPC；-SANpcTest=1234 可只选其中几项。玩家车由这里按键驾驶。 */
namespace
{
	template <class TC, class TF, class TL, class TR, class TP, class TQ> void NpcTest(TC* City, float Dt, TF& Fleets, const TL& Loops, TR& Rigs, TP& Parked, const TQ& Parts)
	{
		static FString Only = TEXT("12345678"); static int32 St = -1, N = 0, K = -1, I = -1, Pt = 0, Fr = 0; static float T = 0, Mn, MnAll, MnFwd, Mo, Ma, V0, Lat, Mr; static bool bSaw = false, bBumped = false; static FString Kind; static FRandomStream Rn(77); static FVector Go; static TMap<FIntPoint, TTuple<FVector, float, float, int32>> Last; static int32 PutFr = 0, SwapN = 0; static float SwapMax = 0; static TArray<float> Gaps, Offs, Accs, Froms;
		static int32 Off = 0, OffN = 0, Wall = 0, Jump = 0, Pierce = 0, Hits = 0, Full = 0, Made = 0, Reacts[2][8] = {}, Ret = 0, RetN = 0, Acted = 0; static float Deep = 0, BypMax = 0, LeftMax = 0, RightMax = 0, PMax = 0, PGap = 0, PStep = 0, MaxStep = 0, AccMax = 0, OffMax = 0; static double MsT = 0; static TArray<FIntPoint> Lost; static TSet<FIntPoint> Watch; static float WatchT = 0;
		UWorld* W = City->GetWorld(); const APlayerController* PC = W->GetFirstPlayerController(); ASACar* Car = PC ? Cast<ASACar>(PC->GetPawn()) : nullptr; if (!Car || W->GetTimeSeconds() < 3 || Dt <= 0) return; USAChassis* Ch = Car->Chassis; const FVector P = Car->GetActorLocation(), F = Car->GetActorForwardVector(), V = Car->GetVelocity(); const FVector2D D = Dims(Ch->CarId); FCollisionQueryParams Pm(NAME_None, false, Car); FHitResult H; Car->bAutoKeys = true;
		if (St < 0) { FParse::Value(FCommandLine::Get(), TEXT("SANpcTest="), Only); St = 0; T = 0; N = 0; MoveMs = MoveMax = 0; MoveN = 0; }
		static const TCHAR* Cm[] = { TEXT("提前让"), TEXT("迟疑"), TEXT("急刹"), TEXT("躲错边"), TEXT("闪灯"), TEXT("不让") }; static const TCHAR* Wm[] = { TEXT("停步"), TEXT("后退"), TEXT("闪开"), TEXT("愣住"), TEXT("没注意") };
		auto Pose = [&](int32 Kk, int32 Ii) { auto& M = Fleets[Kk].M[Ii]; return M.bOut && M.Rig >= 0 ? Rigs[M.Rig]->GetActorTransform() : Fleets[Kk].T[Ii]; };
		auto Size = [&](int32 Kk) { return Fleets[Kk].bReal ? Dims(Fleets[Kk].Name.Mid(6)) : FVector2D(560, 130); };
		auto Put = [&](const FVector& X, const FVector& Dir, float Slip, float Sp) { Ch->Repair(); FHitResult Q; FVector Y = X; if (W->LineTraceSingleByChannel(Q, X + FVector(0, 0, 150), X - FVector(0, 0, 200), ECC_Visibility, Pm)) Y = Q.ImpactPoint; FRotator R = Dir.Rotation(); R.Yaw += Slip; Ch->Teleport(FTransform(R, Y + FVector(0, 0, 8)), Sp); if (Slip != 0) Ch->SetPhysicsLinearVelocity(Dir * Sp); Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; Car->CarHits = 0; bBumped = false; Last.Reset(); PutFr = Fr; };
		auto Steer = [&](const FVector& X) { const FVector L = Ch->GetComponentTransform().InverseTransformPosition(X) * .01f; Car->KeySteer = sa::steerStick(FMath::Atan(2 * Ch->Sim.s.wb() * L.Y / FMath::Max(L.SizeSquared2D(), 1.)) * 1.2f, Ch->Drv, sa::telemetry(Ch->Sim)); };
		auto Free = [&](float Tail0, float Tail1, float Ahead) { for (int32 Q = 0; Q < 4000; ++Q) { const int32 Kk = Rn.RandRange(0, Fleets.Num() - 1); if (!Fleets[Kk].bReal) continue; const int32 Ii = Rn.RandRange(0, Fleets[Kk].M.Num() - 1); const auto& M = Fleets[Kk].M[Ii]; const auto& L = Loops[M.Loop]; if (M.bOut || M.bGone || M.V < 750 || M.LeadK < 0 || M.TailK < 0 || FMath::Abs(M.Off) > 5) continue; const auto& Ld = Fleets[M.LeadK].M[M.LeadI]; const auto& Tl = Fleets[M.TailK].M[M.TailI]; const float Len = L.S.Last(), G = FMath::Fmod(Ld.S - M.S + Len, Len), B = FMath::Fmod(M.S - Tl.S + Len, Len); if (Ld.bGone || Tl.bGone || Ld.bOut || Tl.bOut || G < Ahead || B < Tail0 || B > Tail1) continue; bool bOk = true; for (float X = -4500; X < 9000 && bOk; X += 500) { const float S = FMath::Fmod(M.S + X + Len, Len); bOk = L.Vm[FMath::Clamp(Algo::LowerBound(L.S, S), 0, L.Vm.Num() - 1)] > 1900; } if (!bOk) continue; K = Kk; I = Ii; return true; } return false; };
		auto Next = [&] { T = 0; ++N; K = -1; Pt = 0; Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; }; auto Stage = [&] { ++St; T = 0; N = 0; K = -1; Pt = 0; };
		auto Med = [](TArray<float> A, float Q) { if (!A.Num()) return 0.f; A.Sort(); return A[FMath::Clamp(int32(A.Num() * Q), 0, A.Num() - 1)]; };
		T += Dt; ++Fr; if (St < 8 && !Only.Contains(FString::FromInt(St + 1))) { Stage(); return; }

		// 全程监看玩家附近所有车：逐帧位移是否连续、有没有压上路缘或进护栏、车与车有没有重叠
		TArray<FIntPoint, TInlineAllocator<64>> Q; for (int32 Kk = 0; Kk < Fleets.Num(); ++Kk) for (int32 Ii = 0; Ii < Fleets[Kk].M.Num(); ++Ii) if (!Fleets[Kk].M[Ii].bGone && FVector::DistSquared(Fleets[Kk].T[Ii].GetLocation(), P) < FMath::Square(8000.f)) Q.Emplace(Kk, Ii);
		float Near = 1e9f, NearL = 1e9f; FIntPoint NearC(-1, -1); for (const FIntPoint& X : Q)
		{
			const auto& M = Fleets[X.X].M[X.Y]; const FTransform Tr = Pose(X.X, X.Y); const FVector Lc = Tr.GetLocation(), Fw = Tr.GetUnitAxis(EAxis::X), Rt = RightOf(Fw); const bool bWreck = M.bOut && M.Rig >= 0 && Rigs[M.Rig]->bHit;
			if (auto* O = Last.Find(X)) { const float Vv = M.bOut ? 0 : FVector2D(M.V, M.OffV).Size() * Dt, Sp = (Lc - O->template Get<0>()).Size2D() - Vv; if (!M.bOut && O->template Get<1>() >= 0 && O->template Get<3>() == Fr - 1 && Fr > PutFr + 20) { if (Fleets[X.X].bCar) { MaxStep = FMath::Max(MaxStep, Sp); if (Sp > 15) { ++Jump; if (Jump < 12) UE_LOG(LogTemp, Display, TEXT("SA_NPC 跳变 %.0f cm %s 速度 %.0f 横移 %.0f/%.0f 状态 %d"), Sp, *Fleets[X.X].Name, M.V, M.Off, M.OffV, M.Act); } AccMax = FMath::Max(AccMax, FMath::Abs(M.OffV - O->template Get<2>()) / Dt); if (M.Act == 4) BypMax = FMath::Max(BypMax, FMath::Abs(M.Off)); else if (M.Act == 2) { OffMax = FMath::Max(OffMax, FMath::Abs(M.Off)); LeftMax = FMath::Max(LeftMax, -M.Off); RightMax = FMath::Max(RightMax, M.Off); } } else PStep = FMath::Max(PStep, Sp); } }
			if (auto* O = Last.Find(X); O && (O->template Get<1>() < 0) != M.bOut && O->template Get<3>() == Fr - 1 && Fr > PutFr + 20 && Fleets[X.X].bCar) { ++SwapN; SwapMax = FMath::Max(SwapMax, float((Lc - O->template Get<0>()).Size() - FVector2D(M.V, M.OffV).Size() * Dt)); }
			Last.Add(X, MakeTuple(Lc, M.bOut ? -1.f : 1.f, M.OffV, Fr));
			if (!Fleets[X.X].bCar) { if (M.Off != 0 && Fr % 6 == 0 && FMath::Abs(M.Off) > 25 && W->LineTraceSingleByChannel(H, Lc + FVector(0, 0, 60), Lc - FVector(0, 0, 150), ECC_Visibility, Pm)) { const float G = FMath::Abs(Lc.Z - H.ImpactPoint.Z); PGap = FMath::Max(PGap, G); } continue; }
			const FVector2D Sz = Size(X.X); const float G = Apart(P - Lc, Fw, Sz, F, D); if (FMath::Abs(P.Z - Lc.Z) < 300) { Near = FMath::Min(Near, G); if (!bWreck && FMath::Abs((P - Lc) | Rt) < 230 && G < NearL) { NearL = G; NearC = X; } }
			if (!bWreck && FMath::Abs(M.Off) > 30 && Fr % 6 == 0) { ++OffN; for (float Sg : { -1.f, 1.f }) { if (W->LineTraceSingleByChannel(H, Lc + FVector(0, 0, 55), Lc + FVector(0, 0, 55) + Rt * Sg * Sz.Y, ECC_Visibility, Pm)) { if (++Wall < 12) UE_LOG(LogTemp, Display, TEXT("SA_NPC 进墙 %s 风格 %d 横移 %.0f 目标 %.0f/%.0f 余量 %.0f~%.0f 状态 %d V%.0f %s %s"), *Fleets[X.X].Name, M.Style, M.Off, M.Lane, M.Goal, M.RL, M.RR, M.Act, M.V, *GetNameSafe(H.GetActor()), *GetNameSafe(Cast<UStaticMeshComponent>(H.GetComponent()) ? Cast<UStaticMeshComponent>(H.GetComponent())->GetStaticMesh() : nullptr)); } if (W->LineTraceSingleByChannel(H, Lc + Rt * Sg * Sz.Y + FVector(0, 0, 90), Lc + Rt * Sg * Sz.Y - FVector(0, 0, 90), ECC_Visibility, Pm)) { const UStaticMeshComponent* C = Cast<UStaticMeshComponent>(H.GetComponent()); const FString Nm = C && C->GetStaticMesh() ? SASurfName(C->GetStaticMesh()->GetName()) : FString(); if (Nm.StartsWith(TEXT("W_side")) || Nm.StartsWith(TEXT("W_terrain")) || Nm.StartsWith(TEXT("W_plaza"))) { ++Off; if (Off < 12) UE_LOG(LogTemp, Display, TEXT("SA_NPC 压路缘 %s 横移 %.0f 余量 %.0f~%.0f 状态 %d %s"), *Fleets[X.X].Name, M.Off, M.RL, M.RR, M.Act, *Nm); } } } }
			if (Fr % 6 == 0) for (const FIntPoint& Y : Q) if (Fleets[Y.X].bCar && (Y.X > X.X || (Y.X == X.X && Y.Y > X.Y))) { const auto& O = Fleets[Y.X].M[Y.Y]; const bool bOw = O.bOut && O.Rig >= 0 && Rigs[O.Rig]->bHit; if (!bWreck && !bOw) continue; const FTransform Tq = Pose(Y.X, Y.Y); if (FMath::Abs(Tq.GetLocation().Z - Lc.Z) < 200 && Apart(Tq.GetLocation() - Lc, Fw, Sz, Tq.GetUnitAxis(EAxis::X), Size(Y.X)) < -12) { if (M.bOut && O.bOut) { const float Dp = -Apart(Tq.GetLocation() - Lc, Fw, Sz, Tq.GetUnitAxis(EAxis::X), Size(Y.X)); if (FMath::Abs(Tq.GetLocation().Z - Lc.Z) < 40) Deep = FMath::Max(Deep, Dp); continue; } ++Pierce; if (Pierce < 12) UE_LOG(LogTemp, Display, TEXT("SA_NPC 重叠 %s(换%d) %s(换%d) V %.0f %.0f"), *Fleets[X.X].Name, M.bOut, *Fleets[Y.X].Name, O.bOut, M.V, O.V); } }
		}
		bBumped |= Car->CarHits > 0; int32 Act = 0; for (auto& R : Rigs) Act += R && R->bActive; Full = FMath::Max(Full, Act);
		auto Brake = [&] { const float Vx = Ch->Sim.vx; Car->KeyBrake = Vx > .7f; Car->KeyThrottle = Vx < -.7f; };

		if (St == 0)   // 追尾后倒车 6 秒
		{
			static TArray<float> Wk; static float WkMin = 1e9f; static int32 WkHit = 0; static FVector W0;
			if (N >= 18) { UE_LOG(LogTemp, Display, TEXT("SA_NPC 倒向被撞车汇总 次数 %d 最小间距 中位 %.1f 最小 %.1f m 倒车中又碰上 %d 次"), Wk.Num(), Med(Wk, .5f) / 100, Med(Wk, 0) / 100, WkHit); UE_LOG(LogTemp, Display, TEXT("SA_NPC 倒车汇总 次数 %d 倒车中同车道后车最小间距 中位 %.1f 最小 %.1f m；停下后后车间距 中位 %.1f 最小 %.1f m"), Gaps.Num(), Med(Gaps, .5f) / 100, Med(Gaps, 0) / 100, Med(Froms, .5f) / 100, Med(Froms, 0) / 100); Stage(); return; }
			if (K < 0) { if (!Free(4500, 9000, 2500)) { Next(); return; } const auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop]; V0 = M.V; Put(At(L, M.S - 1100), (At(L, M.S - 1000) - At(L, M.S - 1200)).GetSafeNormal(), 0, M.V + 900); T = 0; Mn = MnAll = 1e9f; return; }
			auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop];
			if (Pt == 0) { Steer(At(L, M.S - 100)); Car->KeyThrottle = 1; if (bBumped) { Pt = 1; T = 0; } else if (T > 4) Next(); }
			else if (Pt == 1) { Car->KeySteer = 0; Brake(); if (T > 1 && FMath::Abs(Ch->Sim.vx) < .8f) { Pt = 2; T = 0; Go = P; if (N >= 10) { if (M.bGone) { Next(); return; } const FTransform X = Pose(K, I); W0 = X.GetLocation(); const FVector Fw = X.GetUnitAxis(EAxis::X); Put(W0 + Fw * (Size(K).X + D.X + 1100), Fw, 0, 0); Pt = 4; WkMin = 1e9f; } } else if (T > 6) Next(); }
			else if (Pt == 2) { Car->KeyThrottle = 0; Car->KeyBrake = Ch->Sim.vx > -4.5; MnAll = FMath::Min(MnAll, Near); if (NearL < Mn) { Mn = NearL; const auto& O = Fleets[NearC.X].M[NearC.Y]; const FTransform X = Pose(NearC.X, NearC.Y); Kind = FString::Printf(TEXT("%s T%.1f 前方%.0f 横%.0f V%.0f Vt%.0f 横移%.0f 状态%d 刚体%d 同路线%d"), *Fleets[NearC.X].Name, T, (P - X.GetLocation()) | X.GetUnitAxis(EAxis::X), (P - X.GetLocation()) | X.GetUnitAxis(EAxis::Y), O.V, O.Vt, O.Off, O.Act, O.bOut, O.Loop == M.Loop); } if (T > 6) { Pt = 3; T = 0; } }
			else if (Pt == 4)   // 倒到离它原先停的地方只剩 2 m 为止，看它让出多少
			{
				if (M.bGone) { Next(); return; } const FTransform X = Pose(K, I); const FVector Lc = X.GetLocation(), Fw = X.GetUnitAxis(EAxis::X); const float G = Apart(P - Lc, Fw, Size(K), F, D), G0 = Apart(P - W0, Fw, Size(K), F, D); WkMin = FMath::Min(WkMin, G); Car->KeyThrottle = 0; Car->KeyBrake = G0 > 350 && Ch->Sim.vx > -2.2; if (G0 <= 350) Brake();
				if (T > 10) { Wk.Add(WkMin); WkHit += Car->CarHits > 0; UE_LOG(LogTemp, Display, TEXT("SA_NPC 倒向被撞车 %d 起始 11 m 玩家离它原位 %.1f m 实际间距 %.1f m 过程最小 %.1f m 它让开 %.1f m 又碰上 %d 吸能 %.0f kJ"), N, G0 / 100, G / 100, WkMin / 100, FVector::Dist(Lc, W0) / 100, Car->CarHits, M.bOut ? Rigs[M.Rig]->Chassis->Absorbed / 1000 : -1.f); Next(); }
			}
			else { Brake(); if (T > 5) { const FTransform X = Pose(K, I); const float Gh = M.bGone ? -1 : Apart(P - X.GetLocation(), X.GetUnitAxis(EAxis::X), Size(K), F, D); if (Mn < 1e8f) Gaps.Add(Mn); if (NearL < 1e8f) Froms.Add(NearL); UE_LOG(LogTemp, Display, TEXT("SA_NPC 倒车 %d 退了 %.1f m 倒车中 同车道后车最小 %.1f m 所有车最小 %.1f m；停下 5 秒后 后车 %.1f m 被撞车 %.1f m（-1 没有，-99 已清理）"), N, FVector::Dist(P, Go) / 100, Mn > 1e8f ? -1 : Mn / 100, MnAll / 100, NearL > 1e8f ? -1 : NearL / 100, Gh < -.9f ? -99.f : Gh / 100); UE_LOG(LogTemp, Display, TEXT("SA_NPC    最近的是 %s"), Mn > 1e8f ? TEXT("无") : *Kind); Next(); } }
		}
		else if (St == 1)   // 极端驾驶
		{
			static int32 Cnt[6][3] = {}, Nope = 0; static float Mg = 1e9f, Vm0 = 0, Vm1 = 0; static float SumO[6] = {}, MaxO[6] = {}, MaxA[6] = {}, SumR[6] = {}; static int32 NA[6] = {}, BadN = 0; static const TCHAR* Km[] = { TEXT("逆行 90 km/h"), TEXT("后方高速逼近"), TEXT("漂移逼近"), TEXT("甩尾横在路中") };
			if (N >= 160)
			{
				int32 Sum = 0; for (auto& X : Cnt) Sum += X[0]; for (int32 X = 0; X < 6; ++X) UE_LOG(LogTemp, Display, TEXT("SA_NPC 性格 %s 遇到 %d（%.0f%%） 有反应 %d 被撞 %d 横移平均 %.2f 最大 %.2f m 横向加速度最大 %.1f m/s² 反应时刻平均 %.2f s"), Cm[X], Cnt[X][0], 100.f * Cnt[X][0] / FMath::Max(Sum, 1), Cnt[X][1], Cnt[X][2], SumO[X] / FMath::Max(Cnt[X][0], 1) / 100, MaxO[X] / 100, MaxA[X] / 100, SumR[X] / FMath::Max(NA[X], 1));
				UE_LOG(LogTemp, Display, TEXT("SA_NPC 避让后回到车道 %d / %d（未被撞的） 没靠近不计入 %d"), Ret, RetN, Nope); Stage(); return;
			}
			if (K < 0)
			{
				if (!Free(3000, 60000, 6000)) { Next(); return; } const auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop]; const int32 Ty = N % 4; Lat = Rn.FRandRange(-70, 70); auto Dir = [&](float S) { return (At(L, S + 100) - At(L, S - 100)).GetSafeNormal(); }; const float S = Ty == 0 ? M.S + (M.V + 2500) * 2.f : Ty == 1 ? M.S - 3600 : Ty == 2 ? M.S + (M.V + 1700) * 1.5f : M.S + 3200; const FVector X = At(L, S) + RightOf(Dir(S)) * Lat;
				Put(X, Dir(S) * (Ty == 1 ? 1.f : -1.f), Ty == 2 ? (N & 4 ? 35.f : -35.f) : Ty == 3 ? 80.f : 0.f, Ty == 0 ? 2500.f : Ty == 1 ? M.V + 1300.f : Ty == 2 ? 1700.f : 250.f); T = 0; Mo = Ma = 0; Mr = -1; bSaw = false; V0 = M.OffV; Mg = 1e9f; Vm0 = Vm1 = M.V; Pt = 0; return;
			}
			auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop]; const int32 Ty = N % 4; const bool bW = M.bGone || (M.bOut && Rigs[M.Rig]->bHit);
			if (!bW) { const FTransform X = Pose(K, I); Mg = FMath::Min(Mg, Apart(P - X.GetLocation(), X.GetUnitAxis(EAxis::X), Size(K), F, D)); if (T < 4) Vm1 = FMath::Min(Vm1, M.V); } else Mg = 0;
			if (Pt == 0 && T > 5.5f && !bW) { Pt = 1; const float S = M.S - 16000; Put(At(L, S), (At(L, S + 100) - At(L, S - 100)).GetSafeNormal(), 0, 0); }
			if (T < 4) { if (Ty != 2) { float Ds, La; FVector Pd; if (OnLoop(L, M.S, P, 9000, Ds, La, Pd)) { const float Sg = (Pd | F) > 0 ? 1.f : -1.f; const float S = M.S + Ds + Sg * 1200; Steer(At(L, S) + RightOf(Pd) * Lat); } } Car->KeyThrottle = Ty < 2; Car->KeyBrake = 0; } else { Car->KeySteer = 0; Brake(); }
			static bool bPrevOut = false; if (!bW) { Mo = FMath::Max(Mo, FMath::Abs(M.Off)); if (!M.bOut && !bPrevOut) Ma = FMath::Max(Ma, FMath::Abs(M.OffV - V0) / Dt); } V0 = M.OffV; bPrevOut = M.bOut; if (!bSaw && !bW && T < 5 && (M.Act == 2 && (FMath::Abs(M.Off) > 12 || M.Brk == 3 || M.Brk == 4 || M.V < Vm0 * .75f))) { bSaw = true; Mr = T; }
			if (T > 14 || (bW && T > 2.5f)) { const int32 X = M.Mood; if (Mg > (Ty == 3 ? 1800 : 600)) { ++Nope; Next(); return; } ++Cnt[X][0]; Cnt[X][1] += bSaw; Cnt[X][2] += bW; SumO[X] += Mo; MaxO[X] = FMath::Max(MaxO[X], Mo); MaxA[X] = FMath::Max(MaxA[X], Ma); if (Mr >= 0) { SumR[X] += Mr; ++NA[X]; } if (bSaw && !bW) { ++RetN; Ret += FMath::Abs(M.Off) < 20; } if (N < 24) UE_LOG(LogTemp, Display, TEXT("SA_NPC %s → %s %s 横移 %.2f m 车速 %.0f→%.0f km/h 最近 %.1f m %s"), Km[Ty], Cm[X], bSaw ? TEXT("反应") : TEXT("无反应"), Mo / 100, Vm0 * .036f, Vm1 * .036f, Mg / 100, bW ? TEXT("撞上") : TEXT("避开")); Next(); }
		}
		else if (St == 2)   // 撞坏 → 清理 → 复原
		{
			auto Report = [&](const TCHAR* S) { int32 G = 0, Pk = 0, Wr = 0; for (auto& X : Fleets) for (auto& M : X.M) G += M.bGone; for (auto& X : Parked) for (uint8 O : X.Out) Pk += O == 2; for (auto& R : Rigs) Wr += R && R->bActive && R->bHit; UE_LOG(LogTemp, Display, TEXT("SA_NPC %s：撞坏仍在场 %d 已清理未复原 车流 %d 停放 %d 累计清理 %d 复原 %d 刚体名额不足 %d 次"), S, Wr, G, Pk, Wiped, Reborn, NoRig); };
			static TArray<FIntPoint> Cl, Mv, All, Gone; static FVector Mid; static int32 Round = 0, Rounds = 1, Miss = 0, Again = 0; static double Arrive = 0; constexpr int32 NF = 8;
			auto Road = [&](float D0, float D1) { FVector Best = Mid; float Bd = 1e18f; for (const auto& L : Loops) if (L.P.Num() && L.S.Last() > 25000) for (int32 X = 0; X + 1 < L.P.Num(); X += 2) { const float Ds = FVector::Dist2D(L.P[X], Mid); if (Ds > D0 && Ds < D1 && FMath::Abs(Ds - (D0 + D1) / 2) < Bd && !FSAZones::Get().Why(L.P[X])) { Bd = FMath::Abs(Ds - (D0 + D1) / 2); Best = L.P[X]; } } return Best; };
			auto Check = [&](const TCHAR* S) { int32 Bad = 0, Bo = 0, Fg = 0, Fs = 0; for (const FIntPoint& X : Cl) { FTransform A; Parked[X.X].C->GetInstanceTransform(X.Y, A, true); Bad += !A.Equals(Parts[Parked[X.X].Part].T[X.Y], .5f); if (const uint8 O = Parked[X.X].Out[X.Y]) { ++Bo; float Dn = 1e9f; bool bH = false; for (auto& R : Rigs) if (R && R->bActive && R->Kind == -2 - X.X && R->Index == X.Y) { bH = R->bHit; Dn = FVector::Dist(R->GetActorLocation(), P); } UE_LOG(LogTemp, Display, TEXT("SA_NPC    未复原：标记 %d（1 临时刚体 2 已清理） 被撞 %d 离玩家 %.0f m"), O, bH, O == 1 ? Dn / 100 : FVector::Dist(Parts[Parked[X.X].Part].T[X.Y].GetLocation(), P) / 100); } } for (const FIntPoint& X : Mv) { const auto& M = Fleets[X.X].M[X.Y]; Fg += M.bGone; Fs += !M.bGone && !M.bOut && M.V > 200; } UE_LOG(LogTemp, Display, TEXT("SA_NPC %s：停放车 %d 辆，不在原位 %d、状态未复原 %d；撞过的行驶车 %d 辆，仍缺失 %d、已在路线上行驶 %d；玩家离停车区 %.0f m"), S, Cl.Num(), Bad, Bo, Mv.Num(), Fg, Fs, FVector::Dist(P, Mid) / 100); };
			if (!Cl.Num())   // 选停放车最密的一片，24 辆都在 130 m 内
			{
				{ int32 Zb = 0, Za = 0; TMap<FString, int32> Zm; for (const auto& L : Loops) if (L.P.Num() && L.S.Last() > 25000) for (const FVector& Zp : L.P) { ++Za; if (const TCHAR* Zw = FSAZones::Get().Why(Zp)) { ++Zb; if (++Zm.FindOrAdd(Zw) % 40 == 1) UE_LOG(LogTemp, Display, TEXT("SA_NPC 车流行驶线在重置区内 %s %.1f %.1f %.1f"), Zw, Zp.X / 100, Zp.Y / 100, Zp.Z / 100); } } UE_LOG(LogTemp, Display, TEXT("SA_NPC 车流行驶线采样点 %d 个，落在重置区内 %d 个"), Za, Zb); }
				Report(TEXT("开始前")); TArray<TPair<FVector, FIntPoint>> A; for (int32 Kk = 0; Kk < Parked.Num(); ++Kk) for (int32 Ii = 0; Ii < Parked[Kk].Out.Num(); ++Ii) A.Emplace(Parts[Parked[Kk].Part].T[Ii].GetLocation(), FIntPoint(Kk, Ii)); int32 Bn = 0; for (const auto& X : A) { int32 C = 0; for (const auto& Y : A) C += FVector::DistSquared(X.Key, Y.Key) < FMath::Square(9000.f); if (C > Bn) { Bn = C; Mid = X.Key; } }
				A.Sort([](const auto& X, const auto& Y) { return FVector::DistSquared(X.Key, Mid) < FVector::DistSquared(Y.Key, Mid); }); FParse::Value(FCommandLine::Get(), TEXT("SANpcRounds="), Rounds); for (const auto& X : A) All.Add(X.Value); for (int32 X = 0; X < 24 && X < A.Num(); ++X) Cl.Add(A[X].Value); UE_LOG(LogTemp, Display, TEXT("SA_NPC 停车区半径 %.0f m"), FVector::Dist(A[Cl.Num() - 1].Key, Mid) / 100);
			}
			if (N < NF)   // 先撞行驶中的车
			{
				if (K < 0) { if (!Free(3000, 60000, 2500)) { Next(); return; } const auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop]; Put(At(L, M.S - 1000), (At(L, M.S - 900) - At(L, M.S - 1100)).GetSafeNormal(), 0, M.V + 1100); T = 0; return; }
				const auto& M = Fleets[K].M[I]; if (T < 2.5f) { Steer(At(Loops[M.Loop], M.S - 100)); Car->KeyThrottle = 1; if (M.bOut && Rigs[M.Rig]->bHit) Mv.AddUnique(FIntPoint(K, I)); } else { Next(); if (N == NF) Report(TEXT("撞过行驶中的车后")); }
			}
			else if (N < NF + 24)
			{
				const FIntPoint C = Cl[N - NF]; if (K < 0) { K = 0; const FTransform& X = Parts[Parked[C.X].Part].T[C.Y]; Put(X.GetLocation() - X.GetUnitAxis(EAxis::X) * 640, X.GetUnitAxis(EAxis::X), 0, 1300); T = 0; bSaw = false; }
				if (Parked[C.X].Out[C.Y] == 1) for (auto& R : Rigs) bSaw |= R && R->bActive && R->bHit && R->Kind < -1 && -2 - R->Kind == C.X && R->Index == C.Y; bSaw |= Parked[C.X].Out[C.Y] == 2; if (T > 1.0f) { Made += bSaw; if (bSaw) Gone.AddUnique(C); Next(); if (N == NF + 24) { Report(TEXT("连撞 24 辆停放车后")); UE_LOG(LogTemp, Display, TEXT("SA_NPC 真正撞上 %d 辆，刚体最多同时 %d"), Made, Full); } }
			}
			else if (N == NF + 24) { if (Pt == 0) { Pt = 1; const FVector X = Road(15000, 21000); Put(X, (X - Mid).GetSafeNormal2D(), 0, 0); T = 0; } Brake(); if (T > 4) { Report(TEXT("到 180 m 外背对 4 秒后")); Check(TEXT("180 m 外")); Next(); } }
			else if (N == NF + 25) { if (Pt == 0) { Pt = 1; const FVector X = Road(38000, 52000); Put(X, (X - Mid).GetSafeNormal2D(), 0, 0); T = 0; } Brake(); if (T > 8) { Report(TEXT("到 450 m 外 8 秒后")); int32 Lf = 0; for (const FIntPoint& X : Cl) Lf += Parked[X.X].Out[X.Y] != 0; Miss += Lf; if (Lf) Check(TEXT("450 m 外仍未复原")); Next(); } }
			else { if (Pt == 0) { Pt = 1; Arrive = W->GetTimeSeconds(); const FVector X = Road(1500, 9000); Put(X, (Mid - X).GetSafeNormal2D(), 0, 0); T = 0; } Brake(); if (T > 3) { Check(TEXT("开回停车区后")); for (auto& R : Rigs) if (R && R->bActive && R->Kind < -1 && R->BornAt >= Arrive) { ++Again; UE_LOG(LogTemp, Display, TEXT("SA_NPC    回来后 %.1f 秒新换成刚体的停放车，被撞 %d 离玩家 %.0f m"), R->BornAt - Arrive, R->bHit, FVector::Dist(R->GetActorLocation(), P) / 100); }
				if (++Round < Rounds) { N = NF; K = -1; Pt = 0; T = 0; Cl.Reset(); for (int32 X = 0; X < 24; ++X) Cl.Add(All[(Round * 24 + X) % All.Num()]); Mid = Parts[Parked[Cl[0].X].Part].T[Cl[0].Y].GetLocation(); Car->KeyThrottle = Car->KeyBrake = 0; return; }
				int32 Bad = 0; for (const FIntPoint& X : Gone) { FTransform A; Parked[X.X].C->GetInstanceTransform(X.Y, A, true); Bad += !A.Equals(Parts[Parked[X.X].Part].T[X.Y], .5f) || Parked[X.X].Out[X.Y]; } UE_LOG(LogTemp, Display, TEXT("SA_NPC 压力汇总 往返 %d 轮 真正撞过 %d 辆 远处未复原累计 %d 回来后被新碰到 %d 最终仍不在原位 %d"), Rounds, Gone.Num(), Miss, Again, Bad); Stage(); } }
		}
		else if (St == 3)   // 行人
		{
			static int32 Pc[5][2] = {}; static float Po[5] = {}, Pd0[5] = {}; if (N >= 60) { int32 Sum = 0; for (auto& X : Pc) Sum += X[0]; for (int32 X = 0; X < 5; ++X) UE_LOG(LogTemp, Display, TEXT("SA_NPC 行人 %s 遇到 %d（%.0f%%） 有反应 %d 横移最大 %.2f m 沿路位移平均 %.2f m"), Wm[X], Pc[X][0], 100.f * Pc[X][0] / FMath::Max(Sum, 1), Pc[X][1], Po[X] / 100, Pd0[X] / FMath::Max(Pc[X][0], 1) / 100); UE_LOG(LogTemp, Display, TEXT("SA_NPC 行人 单帧多余位移最大 %.1f cm 横移时脚底离地最大 %.1f cm"), PStep, PGap); Stage(); return; }
			if (K < 0) { for (int32 X = 0; X < 3000 && K < 0; ++X) { const int32 Kk = Rn.RandRange(0, Fleets.Num() - 1); if (Fleets[Kk].bCar) continue; const int32 Ii = Rn.RandRange(0, Fleets[Kk].M.Num() - 1); const auto& M = Fleets[Kk].M[Ii]; if (M.Act || M.Off != 0) continue; const FTransform& Tr = Fleets[Kk].T[Ii]; const FVector Lc = Tr.GetLocation(); for (float Yw : { 90.f, 270.f, 0.f, 180.f, 45.f, 135.f }) { const FVector Dr = FRotator(0, Tr.Rotator().Yaw + Yw, 0).Vector(), A = Lc - Dr * 2200 + RightOf(Dr) * 90; if (W->LineTraceSingleByChannel(H, A + FVector(0, 0, 70), Lc + FVector(0, 0, 70), ECC_Visibility, Pm) || !W->LineTraceSingleByChannel(H, A + FVector(0, 0, 100), A - FVector(0, 0, 60), ECC_Visibility, Pm)) continue; K = Kk; I = Ii; Put(A, Dr, 0, 1500); break; } } if (K < 0) { Next(); return; } T = 0; Mo = 0; bSaw = false; V0 = Fleets[K].M[I].S; return; }
			auto& M = Fleets[K].M[I]; Mo = FMath::Max(Mo, FMath::Abs(M.Off)); bSaw |= M.Act == 2; if (T > 1.3f) Brake(); if (T > 3) { const int32 X = M.Mood; ++Pc[X][0]; Pc[X][1] += bSaw; Po[X] = FMath::Max(Po[X], Mo); Pd0[X] += M.S - V0; Next(); }
		}
		else if (St < 7)   // 5 粗鲁 6 漂移 7 好胜：玩家车按路线平移当镜头或超车者，不参与碰撞
		{
			static const TCHAR* Sn[] = { TEXT("普通"), TEXT("粗鲁"), TEXT("漂移"), TEXT("好胜") }; const int32 Want = St == 4 ? Rough : St == 5 ? Drifter : Racer, Max = St == 6 ? 40 : 24; const float Dur = St == 6 ? 30 : 22; static int32 Used = 0, Trig = 0, Back = 0, OffR = 0, Sm = 0, Clip = 0, P0 = 0, R0 = 0, Bends = 0, Src = 0, MeClip = 0; static float VMax = 0, VSum = 0, BMax = 0, GMax = 0, GBase = 0, S0 = 0, Vp = 0, La = 0, RT = 0, RSum = 0, AMin = 0; static double Ms0 = 0; static int32 Mn0 = 0; static FCollisionResponseContainer Rsp; static bool bBend = false, bBack = false, bTr = false; static TSet<FIntVector4> Pair, PairB;
			if (N == 0 && K < 0 && Used == 0 && T <= Dt * 1.5f) { int32 C[5] = {}, Al = 0; for (auto& X : Fleets) if (X.bReal) for (auto& M : X.M) { ++C[M.Style]; ++Al; } if (St == 4 || !Only.Contains(TEXT("5"))) UE_LOG(LogTemp, Display, TEXT("SA_NPC 风格占比（%d 辆真车型） 普通 %.1f%% 粗鲁 %.1f%% 漂移 %.1f%% 好胜 %.1f%% 龟速 %.1f%%"), Al, 100.f * C[0] / Al, 100.f * C[1] / Al, 100.f * C[2] / Al, 100.f * C[3] / Al, 100.f * C[4] / Al); P0 = Passed; R0 = Raced; Ms0 = MoveMs; Mn0 = MoveN; }
			if (N >= Max)
			{
				UE_LOG(LogTemp, Display, TEXT("SA_NPC %s 观察 %d 辆 最高 %.0f km/h 平均 %.0f km/h 超过同路车 %d 次 离路采样 %d/%d 穿模车对 %d（没有这类车参与的 %d） Move %.3f ms"), Sn[Want], Used, VMax * .036f, VSum / FMath::Max(Sm, 1) * .036f, Passed - P0, OffR, Sm, Pair.Num(), PairB.Num(), (MoveMs - Ms0) / FMath::Max(MoveN - Mn0, 1));
				if (St == 5) UE_LOG(LogTemp, Display, TEXT("SA_NPC 漂移 过弯甩尾 %d 次 侧滑角最大 %.1f° 轮胎打滑接口给出 %d 次 四轮离地偏差 侧滑时最大 %.1f 平时最大 %.1f cm"), Bends, BMax, Src, GMax, GBase); if (St == 6) UE_LOG(LogTemp, Display, TEXT("SA_NPC 好胜 被超 %d 次 起追 %d（%.0f%%） 反超 %d 追赶平均 %.1f s 与玩家外廓重叠 %d 帧"), Used, Trig, 100.f * Trig / FMath::Max(Used, 1), Back, RSum / FMath::Max(Trig, 1), MeClip);
				Used = Trig = Back = OffR = Sm = Clip = Bends = Src = MeClip = 0; VMax = VSum = BMax = GMax = GBase = RSum = 0; Pair.Reset(); PairB.Reset(); Ghost = 0; Ch->SetCollisionResponseToChannels(Rsp); Stage(); return;
			}
			if (K < 0)
			{
				for (int32 X = 0; X < 6000 && K < 0; ++X) { const int32 Kk = Rn.RandRange(0, Fleets.Num() - 1); if (!Fleets[Kk].bReal) continue; const int32 Ii = Rn.RandRange(0, Fleets[Kk].M.Num() - 1); const auto& M = Fleets[Kk].M[Ii]; if (M.Style != Want || M.bOut || M.bGone || M.V < 400 || M.Lane != 0) continue; if (St == 6) { bool bOk = M.V > 850; for (float Y = -1000; Y < 9000 && bOk; Y += 500) bOk = Loops[M.Loop].Vm[FMath::Clamp(Algo::LowerBound(Loops[M.Loop].S, FMath::Fmod(M.S + Y + Loops[M.Loop].S.Last(), Loops[M.Loop].S.Last())), 0, Loops[M.Loop].Vm.Num() - 1)] > 1700; if (!bOk) continue; } K = Kk; I = Ii; }
				if (K < 0) { N = Max; return; } const auto& M = Fleets[K].M[I]; ++Used; Ghost = St == 6 ? 2 : 1; if (Ch->GetCollisionResponseToChannel(ECC_WorldStatic) != ECR_Ignore) Rsp = Ch->GetCollisionResponseToChannels(); Ch->SetCollisionResponseToAllChannels(ECR_Ignore); S0 = M.S - (St == 6 ? 2500 : St == 5 ? 1300 : 3000); La = St == 6 ? -240.f : 0; Vp = St == 6 ? M.V + 750 : M.V; T = 0; RT = 0; bTr = bBack = bBend = false; Last.Reset(); PutFr = Fr; V0 = M.V0; return;
			}
			auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop]; const float Len = L.S.Last(); float Ah = FMath::Fmod(S0 - M.S + Len * 1.5f, Len) - Len * .5f;
			if (St == 6) { if (Ah > 1800) Vp = FMath::Min(Vp, V0 + 250); if (Ah > 700 || Ah < -4000) La = FMath::Min(La + 160 * Dt, 0.f); if (M.Race > 0) { bTr = true; RT += Dt; if (Ah < -Size(K).X * 2) bBack = true; } } else { Vp += FMath::Clamp((M.S - S0 > 0 ? FMath::Fmod(M.S - S0 + Len, Len) : FMath::Fmod(M.S - S0 + 2 * Len, Len)) - (St == 5 ? 1300.f : 3000.f), -600.f, 600.f) * Dt; Vp = FMath::Clamp(Vp, 0.f, 3500.f); }
			S0 += Vp * Dt; { const FVector X = At(L, S0), Dr = (At(L, S0 + 100) - At(L, S0 - 100)).GetSafeNormal(); Ch->Teleport(FTransform(Dr.Rotation(), X + RightOf(Dr) * La + FVector(0, 0, 8)), Vp); }
			const bool bWatch = Fr > PutFr + 20; if (bWatch && !M.bOut && !M.bGone)
			{
				const FTransform X = Fleets[K].T[I]; const FVector2D Sz = Size(K); VMax = FMath::Max(VMax, M.V); VSum += M.V; ++Sm; BMax = FMath::Max(BMax, FMath::Abs(M.Beta)); if (FMath::Abs(M.Beta) > 8 && !bBend) { bBend = true; ++Bends; } if (FMath::Abs(M.Beta) < 2) bBend = false;
				if (St == 5 && FMath::Abs(M.Beta) > 8) { TArray<FSlip> O; City->SlipSources(X.GetLocation(), 100, O); Src += O.Num(); }
				if (St == 5) { static float Ts = -9; static int32 Sn5 = 0; const float Nw = W->GetTimeSeconds(); if (FMath::Abs(M.Beta) > 12 && Nw - Ts > 1.2f && Sn5 < 16 && FApp::CanEverRender()) { Ts = Nw; UE_LOG(LogTemp, Display, TEXT("SA_NPC 截图 %d %s 侧滑 %.1f° V%.0f"), Sn5, *Fleets[K].Name, M.Beta, M.V * .036f); FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/npc_drift_%02d.png"), Sn5++), false, false); } }
				if (Fr % 6 == 0) { bool bO = false; for (float Sx : { -1.f, 1.f }) for (float Sg : { -1.f, 1.f }) { const FVector C = X.TransformPosition(FVector(Sx * Sz.X * .6f, Sg * Sz.Y * .85f, 0)); if (!W->LineTraceSingleByChannel(H, C + FVector(0, 0, 90), C - FVector(0, 0, 90), ECC_Visibility, Pm)) { bO = true; continue; } const UStaticMeshComponent* Cp = Cast<UStaticMeshComponent>(H.GetComponent()); const FString Nm = Cp && Cp->GetStaticMesh() ? SASurfName(Cp->GetStaticMesh()->GetName()) : FString(); bO |= Nm.StartsWith(TEXT("W_side")) || Nm.StartsWith(TEXT("W_terrain")) || Nm.StartsWith(TEXT("W_plaza")); float& Gm = FMath::Abs(M.Beta) > 8 ? GMax : GBase; Gm = FMath::Max(Gm, FMath::Abs(H.ImpactPoint.Z - C.Z)); } if (bO) { ++OffR; if (OffR < 10) UE_LOG(LogTemp, Display, TEXT("SA_NPC 离路 %s 横移 %.0f 余量 %.0f~%.0f 侧滑 %.0f V%.0f"), Sn[Want], M.Off, M.RL, M.RR, M.Beta, M.V); } }
				if (St == 6 && Apart(P - X.GetLocation(), X.GetUnitAxis(EAxis::X), Sz, F, D) < -5) { static int32 LastN = -1; ++MeClip; if (LastN != N) { LastN = N; const FVector R = P - X.GetLocation(); UE_LOG(LogTemp, Display, TEXT("SA_NPC 与玩家重叠 第 %d 次 追赶 %.1f 玩家在前 %.0f 右 %.0f 速度 %.0f/%.0f 横移 %.0f/%.0f 目标 %.0f 玩家横移 %.0f 状态 %d"), N, M.Race, R | X.GetUnitAxis(EAxis::X), R | X.GetUnitAxis(EAxis::Y), Vp, M.V, M.Off, M.OffV, M.Lane, La, M.Act); } }
			}
			if (bWatch && Fr % 3 == 0) for (int32 X = 0; X < Q.Num(); ++X) if (Fleets[Q[X].X].bCar) for (int32 Y = X + 1; Y < Q.Num(); ++Y) if (Fleets[Q[Y].X].bCar)
			{
				const auto& Ma9 = Fleets[Q[X].X].M[Q[X].Y]; const auto& Mb = Fleets[Q[Y].X].M[Q[Y].Y]; const FTransform Xa = Pose(Q[X].X, Q[X].Y), Xb = Pose(Q[Y].X, Q[Y].Y); const FVector R = Xb.GetLocation() - Xa.GetLocation(); if (R.SizeSquared() > 1300 * 1300 || FMath::Abs(R.Z) > 200) continue; const float G = Apart(R, Xa.GetUnitAxis(EAxis::X), Size(Q[X].X), Xb.GetUnitAxis(EAxis::X), Size(Q[Y].X)); if (G > -5) continue; auto Odd = [](const auto& M9) { return M9.Style != Plain && (M9.Lane != 0 || M9.Race > 0 || FMath::Abs(M9.Beta) > 2 || FMath::Abs(M9.Off) > 12); }; const bool bO = Odd(Ma9) || Odd(Mb); bool bNew = false; (bO ? Pair : PairB).Add(FIntVector4(Q[X].X, Q[X].Y, Q[Y].X, Q[Y].Y), &bNew);
				if (!bNew && bO && Pair.Num() < 14) UE_LOG(LogTemp, Display, TEXT("SA_NPC 穿模 %.2f m 同路线 %d %s 横移%.0f 目标%.0f V%.0f / %s 横移%.0f 目标%.0f V%.0f 夹角%.0f 前后%.0f 左右%.0f"), -G / 100, Ma9.Loop == Mb.Loop, Sn[Ma9.Style], Ma9.Off, Ma9.Lane, Ma9.V, Sn[Mb.Style], Mb.Off, Mb.Lane, Mb.V, FRotator::NormalizeAxis(Xb.Rotator().Yaw - Xa.Rotator().Yaw), R | Xa.GetUnitAxis(EAxis::X), R | Xa.GetUnitAxis(EAxis::Y));
			}
			if (T > Dur || M.bOut || M.bGone || (St == 6 && T > 8 && !bTr) || (bTr && M.Race <= 0 && RT > 0 && T > 4)) { if (St == 6) { Trig += bTr; Back += bBack; RSum += RT; } Next(); }
		}
		else if (St == 7)   // 8 路中停着玩家旧车（单数次）或撞坏车（双数次）：不许穿过，也不能一直堵着
		{
			static ASATraffic* Ob = nullptr; static int32 Thru = 0, Pass = 0, Pair = 0; static float MinG = 1e9f, S0 = 0; static TArray<float> Ts; static FVector Cam; static TSet<FIntPoint> In; static TSet<FIntVector4> Pr;
			if (N >= 12) { UE_LOG(LogTemp, Display, TEXT("SA_NPC 堵路汇总 %d 次 绕过 %d 次 用时中位 %.0f 最长 %.0f s 与障碍最近 %.2f m 穿过 %d 车流互相重叠 %d 对"), N, Pass, Med(Ts, .5f), Med(Ts, 1), MinG / 100, Thru, Pair); Ob->Sleep(); Ghost = 0; Stage(); return; }
			if (K < 0) { if (!Free(1500, 1e9f, 6500)) { N = 12; if (!Ob) Stage(); return; } auto& M = Fleets[K].M[I]; const auto& L = Loops[M.Loop]; S0 = M.S; const FVector X = At(L, S0 + 4000), Dr = (At(L, S0 + 4100) - At(L, S0 + 3900)).GetSafeNormal(); Cam = At(L, S0 + 1500); if (!Ob) { FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; Ob = W->SpawnActor<ASATraffic>(ASATraffic::StaticClass(), FTransform(FVector(0, 0, -50000)), Sp); } else Ob->Sleep(); Ob->Wake(TEXT("santana"), nullptr, FTransform((N & 1 ? RightOf(Dr) * .8f + Dr * .6f : Dr).Rotation(), X + FVector(0, 0, 5)), 0, { 1, 1, 1, 0 }, true); Ob->bHit = N & 1; Ghost = 1; Ch->SetCollisionResponseToAllChannels(ECR_Ignore); T = 0; In.Reset(); return; }
			Ch->Teleport(FTransform(F.Rotation(), Cam + FVector(0, 0, 300)), 0); auto& M = Fleets[K].M[I]; const FVector Op = Ob->GetActorLocation(), Of = Ob->GetActorForwardVector(); const FVector2D Od = Dims(TEXT("santana"));
			if (T > .5f) for (const FIntPoint& X : Q) if (Fleets[X.X].bCar) { const FTransform Xa = Pose(X.X, X.Y); const FVector R = Op - Xa.GetLocation(); if (FMath::Abs(R.Z) > 300) continue; const float G = Apart(R, Xa.GetUnitAxis(EAxis::X), Size(X.X), Of, Od); MinG = FMath::Min(MinG, G); bool bOld = false; if (G < -3) { In.Add(X, &bOld); if (!bOld) { ++Thru; UE_LOG(LogTemp, Display, TEXT("SA_NPC 穿过障碍 %.2f m %s 状态 %d 横移 %.0f 目标 %.0f V%.0f"), -G / 100, *Fleets[X.X].Name, Fleets[X.X].M[X.Y].Act, Fleets[X.X].M[X.Y].Off, Fleets[X.X].M[X.Y].Goal, Fleets[X.X].M[X.Y].V); } }
				if (Fr % 6 == 0) for (const FIntPoint& Y : Q) if (Fleets[Y.X].bCar && (Y.X > X.X || (Y.X == X.X && Y.Y > X.Y))) { const FTransform Xb = Pose(Y.X, Y.Y); const FVector Rr = Xb.GetLocation() - Xa.GetLocation(); if (Rr.SizeSquared() > 1300 * 1300 || FMath::Abs(Rr.Z) > 200 || Apart(Rr, Xa.GetUnitAxis(EAxis::X), Size(X.X), Xb.GetUnitAxis(EAxis::X), Size(Y.X)) > -5) continue; bool bNo = false; Pr.Add(FIntVector4(X.X, X.Y, Y.X, Y.Y), &bNo); if (!bNo) { ++Pair; const auto& A9 = Fleets[X.X].M[X.Y]; const auto& B9 = Fleets[Y.X].M[Y.Y]; UE_LOG(LogTemp, Display, TEXT("SA_NPC 堵路时重叠 同路线 %d 横移 %.0f/%.0f 状态 %d/%d V%.0f/%.0f 风格 %d/%d"), A9.Loop == B9.Loop, A9.Off, B9.Off, A9.Act, B9.Act, A9.V, B9.V, A9.Style, B9.Style); } } }
			const float Len = Loops[M.Loop].S.Last(), Go9 = FMath::Fmod(M.S - S0 + Len * 1.5f, Len) - Len * .5f; static const float JamT = [] { float V = 90; FParse::Value(FCommandLine::Get(), TEXT("SANpcJam="), V); return V; }(); if (Go9 > 5200 || T > JamT) { const bool bGo = Go9 > 5200; Pass += bGo; if (bGo) Ts.Add(T); UE_LOG(LogTemp, Display, TEXT("SA_NPC 堵路 %d %s %s 用时 %.0f s 性格 %s 风格 %d 横移 %.0f 状态 %d 余量 %.0f~%.0f"), N, N & 1 ? TEXT("撞坏车斜停") : TEXT("旧车"), bGo ? TEXT("绕过") : TEXT("没过去"), T, Cm[M.Mood], M.Style, M.Off, M.Act, M.RL, M.RR); Next(); }
		}
		else { UE_LOG(LogTemp, Display, TEXT("SA_NPC 全程：避让最大横移 %.2f m（左 %.2f 右 %.2f） 绕行堵路车最大横移 %.2f m 横向加速度最大 %.1f m/s² 单帧多余位移最大 %.1f cm（跳变 %d 次） 横移采样 %d 压上人行道 %d 进护栏 %d 行驶中的车穿进撞坏车 %d 次 刚体相撞外廓最深重叠 %.2f m 实例与刚体互换 %d 次 互换时多余位移最大 %.1f cm"), OffMax / 100, LeftMax / 100, RightMax / 100, BypMax / 100, AccMax / 100, MaxStep, Jump, OffN, Off, Wall, Pierce, Deep / 100, SwapN, SwapMax); UE_LOG(LogTemp, Display, TEXT("SA_NPC Move 平均 %.3f ms 最大 %.2f ms（%d 帧） 完成"), MoveMs / FMath::Max(MoveN, 1), MoveMax, MoveN); FPlatformMisc::RequestExit(false); T = -1e9f; }
	}
}
