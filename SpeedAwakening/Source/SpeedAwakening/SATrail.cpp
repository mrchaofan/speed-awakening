#include "SATrail.h"
#include "SACar.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAZones.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"

namespace
{
	/** 脚下是沥青或铺装，不是坡地、桥墩 */
	bool Paved(const UWorld* W, const FVector& P, const AActor* Skip)
	{
		FHitResult H; if (!W->LineTraceSingleByChannel(H, P + FVector(0, 0, 60), P - FVector(0, 0, 120), ECC_Visibility, FCollisionQueryParams(NAME_None, false, Skip)) || H.ImpactNormal.Z < .8f) return false;
		const auto* C = Cast<UStaticMeshComponent>(H.GetComponent()); if (!C || !C->GetStaticMesh()) return false; const FString N = SASurfName(C->GetStaticMesh()->GetName()); return N.StartsWith(TEXT("C_drive")) || N.StartsWith(TEXT("W_road")) || N.StartsWith(TEXT("W_junction")) || N.StartsWith(TEXT("W_plaza"));
	}
}

void FSATrail::Tick(const ASAGameMode& G, float Dt)
{
	if ((Clock += Dt) < .5f) return; Clock = 0; const ASACar* C = G.Car; if (!C || C->bGarage || !G.bPlaced) return;
	const FTransform X = C->GetActorTransform(); const FVector P = X.GetLocation(), V = C->GetVelocity(), F = X.GetUnitAxis(EAxis::X);
	if (Q.Num() && FVector::DistSquared(Q.Last().P, P) < 800 * 800) return;
	if (C->WheelsOnGround() < 4 || X.GetUnitAxis(EAxis::Z).Z < .85f || V.SizeSquared() < 100 * 100 || (V.GetSafeNormal() | F) < .9f) return;   // 倒车、侧滑、停着都不记
	if (FSAZones::Get().Why(P) || !Paved(G.GetWorld(), P, C)) return; FTransform T; if (!C->Settle(P, X.Rotator().Yaw, T) || FMath::Abs(T.GetLocation().Z - P.Z) > 25 || !G.Vacant(T, 250)) return;
	if (Q.Num() == Cap) Q.RemoveAt(0); Q.Add({ T.GetLocation(), float(X.Rotator().Yaw) });
}

bool FSATrail::Take(const ASAGameMode& G, FTransform& Out, bool bAuto)
{
	const double T = G.GetWorld()->GetTimeSeconds(); const bool bSoon = T - LastAt < 6; LastAt = T; if (bSoon && Q.Num() && (Q.Num() > 1 || bAuto)) Q.Pop();   // 6 s 内又重置：上次那个点丢掉，往更早退
	// 从最近的往早找：先要求四周 14 m 与同车道后方 40 m 没有车；没有就允许沿原车头方向前后挪 24 m 以内再找；还没有就取后方空距最大的（四周 7.5 m，再不行 4.5 m），免得刚放下就被追尾。被车占着的点不删，免得一堵车就被送出几百米
	const ASACity* City = nullptr; if (TActorIterator<ASACity> X(G.GetWorld()); X) City = *X;
	for (int32 Pass = 0; Pass < 4; ++Pass)
	{
		const float Gap = Pass < 2 ? 1200.f : Pass == 2 ? 550.f : 250.f;
		int32 Best = -1; float Room = Gap > 1000 ? 3999.f : -1.f; FTransform B;
		for (int32 I = Q.Num() - 1; I >= 0 && Room < 4000; --I) for (const float D : { 0.f, -800.f, 800.f, -1600.f, 1600.f, -2400.f, 2400.f })
		{
			if (Room >= 4000 || (D != 0 && !Pass)) break;
			const FPose A = Q[I]; const FVector At = A.P + FRotator(0, A.Yaw, 0).Vector() * D; if (!G.Car->Settle(At, A.Yaw, B) || FMath::Abs(B.GetLocation().Z - A.P.Z) > 40 + .12f * FMath::Abs(D) || FSAZones::Get().Why(B.GetLocation()) || !G.Vacant(B, Gap)) continue;
			if (D != 0) { FHitResult H; const FVector Up(0, 0, 90); if (!Paved(G.GetWorld(), B.GetLocation(), G.Car) || G.GetWorld()->LineTraceSingleByChannel(H, A.P + Up, B.GetLocation() + Up, ECC_Camera, FCollisionQueryParams(NAME_None, false, G.Car))) continue; }
			float R = 4000; if (City) { TArray<FVector> Near; City->NearCars(B.GetLocation(), 4000, Near); for (const FVector& C : Near) { const FVector L = B.InverseTransformPosition(C); if (L.X < 0 && FMath::Abs(L.Y) < 300 - .15f * L.X && FMath::Abs(L.Z) < 400) R = FMath::Min(R, float(-L.X)); } }
			if (R > Room) { Room = R; Best = I; Out = B; }
		}
		if (Best >= 0) { if (Pass > 1) UE_LOG(LogTemp, Display, TEXT("SA_TRAIL 附近车多，后方空 %.0f m"), Room / 100); Q.SetNum(Best + 1); return true; }   // 用到的点留着，下次连按才丢；手动连按退到最早的一个就停在那里，自动触发则连它也丢，免得死循环
	}
	// 轨迹点全被车流占着：人就停在安全路面上的话，原地扶正修好，不送去远处的路线点
	const FVector P = G.Car->GetActorLocation(); if (!FSAZones::Get().Why(P) && Paved(G.GetWorld(), P, G.Car) && G.Car->Settle(P, G.Car->GetActorRotation().Yaw, Out) && FMath::Abs(Out.GetLocation().Z - P.Z) < 150 && G.Vacant(Out, 200)) return true;
	if (Q.Num()) UE_LOG(LogTemp, Display, TEXT("SA_TRAIL %d 个轨迹点都不可用，退回路线点"), Q.Num());
	return false;
}

/** 定点落地：-SASettleTest=文件，每行 x y z（厘米）朝向（度）。逐点按重置的方式放车，1.2 s 内量车身高度变化、平移与四轮着地 */
bool FSATrailTest::Settle(ASAGameMode* G, float Dt)
{
	static FString File; static const bool bOn = FParse::Value(FCommandLine::Get(), TEXT("SASettleTest="), File); if (!bOn || !G->Car) return false; ASACar* Car = G->Car; if (G->GetWorld()->GetTimeSeconds() < 3) return true;
	static TArray<FString> L; static int32 I = -1, Bad = 0, None = 0, Full = 0; static float T = -1, Mv = 0, Mx = 0; static FVector P0; if (I < 0) { I = 0; FFileHelper::LoadFileToStringArray(L, *File); }
	const FVector P = Car->GetActorLocation(); Car->bAutoKeys = true;
	if (T >= 0)
	{
		Mv = FMath::Max(Mv, float(FMath::Abs(P.Z - P0.Z))); if ((T += Dt) < 1.2f) return true; const float Sh = FVector::Dist2D(P, P0); Mx = FMath::Max(Mx, Mv); const bool B = Mv > 3 || Sh > 10 || Car->WheelsOnGround() < 4; Bad += B;
		if (B || Mv > 1 || I < 8) UE_LOG(LogTemp, Display, TEXT("SA_ST %d 位置 %.1f %.1f %.1f 高度变化 %.2f cm 平移 %.1f cm 四轮 %d%s"), I, P0.X / 100, P0.Y / 100, P0.Z / 100, Mv, Sh, Car->WheelsOnGround(), B ? TEXT(" 不合格") : TEXT("")); ++I; T = -1;
	}
	for (; I < L.Num(); ++I)
	{
		TArray<FString> V; L[I].ParseIntoArrayWS(V); if (V.Num() < 4) continue; const FVector Q(FCString::Atof(*V[0]), FCString::Atof(*V[1]), FCString::Atof(*V[2])); FTransform X;
		if (!Car->Settle(Q, FCString::Atof(*V[3]), X) || FMath::Abs(X.GetLocation().Z - Q.Z) > 60) { ++None; UE_LOG(LogTemp, Display, TEXT("SA_ST %d 位置 %.1f %.1f %.1f 放不下"), I, Q.X / 100, Q.Y / 100, Q.Z / 100); continue; }
		if (!G->Vacant(X, 250)) { ++Full; continue; }   // 与真实重置同一道空位检查：有墙有物的位置本来就不会选
		Car->ResetTo(X); P0 = Car->GetActorLocation(); T = Mv = 0; return true;
	}
	UE_LOG(LogTemp, Display, TEXT("SA_ST 结束 共 %d 不合格 %d 放不下 %d 有障碍不选 %d 最大高度变化 %.2f cm"), L.Num(), Bad, None, Full, Mx); FPlatformMisc::RequestExit(false); return true;
}

/** 把全图车道当作临时路线交给按键驾驶员开 9 秒，再触发重置；比赛路线因此失效，只用来验证轨迹重置。文件每行：x y z（厘米），“# 名”开始一条 */
bool FSATrailTest::Tick(ASAGameMode* G, float Dt)
{
	if (Settle(G, Dt)) return true;
	static FString File; static const bool bOn = FParse::Value(FCommandLine::Get(), TEXT("SATrailTest="), File); if (!bOn || !G->Car) return false; ASACar* Car = G->Car; if (G->GetWorld()->GetTimeSeconds() < 3) return true;
	static TArray<TArray<FVector>> L; static TArray<FVector> Zp; static int32 I = -1, Ph = 0, R0 = 0, Bad = 0, Back = 0, Rep = 0; static float T = 0, Zs = 0, Mv = 0; static FVector At, First; static TArray<float> Ds; const TCHAR* Nm[] = { TEXT("手动"), TEXT("重置区"), TEXT("落水") };
	if (I < 0) { I = 0; TArray<FString> X; FFileHelper::LoadFileToStringArray(X, *File); for (const FString& S : X) { if (S.StartsWith(TEXT("#"))) { L.AddDefaulted(); continue; } if (S.StartsWith(TEXT("@"))) { TArray<FString> V; S.ParseIntoArrayWS(V); if (V.Num() == 4) Zp.Add(FVector(FCString::Atof(*V[1]), FCString::Atof(*V[2]), FCString::Atof(*V[3]))); continue; } TArray<FString> V; S.ParseIntoArrayWS(V); if (V.Num() == 3 && L.Num()) L.Last().Add(FVector(FCString::Atof(*V[0]), FCString::Atof(*V[1]), FCString::Atof(*V[2]))); } UE_LOG(LogTemp, Display, TEXT("SA_TT 位置 %d"), L.Num()); }
	if (I >= L.Num()) { Ds.Sort(); UE_LOG(LogTemp, Display, TEXT("SA_TT 结束 共 %d 不合格 %d 距离中位 %.1f m 最大 %.1f m 退回路线点 %d"), L.Num(), Bad, Ds.Num() ? Ds[Ds.Num() / 2] : 0, Ds.Num() ? Ds.Last() : 0, Back); FPlatformMisc::RequestExit(false); return true; }
	T += Dt; const FVector P = Car->GetActorLocation(); const int32 K = I % 3;
	if (Ph == 0)
	{
		FSARoute& R = G->Route; R = FSARoute(); R.Pos = L[I]; for (int32 J = 0; J < R.Num(); ++J) { R.Width.Add(600); R.Speed.Add(14); R.S.Add(R.Length); R.Length += FVector::Dist(R.Pos[J], R.Pos[FMath::Min(J + 1, R.Num() - 1)]); }
		FTransform X; if (!Car->Settle(R.Pos[2], R.Dir(2).Rotation().Yaw, X)) { ++Bad; UE_LOG(LogTemp, Display, TEXT("SA_TT %d 起点放不下 不合格"), I); ++I; T = 0; return true; } Car->ResetTo(X); Car->bAutoKeys = true; Car->bParked = false; G->Idx = G->Safe = 2; G->Trail.Clear(); G->Trail.LastAt = -100; Ph = 1; T = 0; return true;
	}
	G->Idx = G->Route.Nearest(P, G->Idx); const int32 N0 = G->Resets; G->Hazard(Dt); G->Trail.Tick(*G, Dt);
	if (Ph == 1)
	{
		if (T < 9 && G->Idx < G->Route.Num() - 30) { G->Drive(Dt); return true; } At = P; R0 = G->Resets; Rep = 0; UE_LOG(LogTemp, Display, TEXT("SA_TT %d 触发前 %.0f km/h 轨迹 %d 点 期间重置 %d"), I, Car->Kmh(), G->Trail.Q.Num(), R0 - N0);
		if (K == 0) G->ResetCar(); else if (K == 1) Car->Chassis->Teleport(FTransform(Car->GetActorRotation(), Zp[I]), 0);
		else { FVector W = FVector::ZeroVector; for (float D = 2000; D < 90000 && W.IsZero(); D += 1500) for (float A = 0; A < 360; A += 15) if (const FVector Q = P + FRotator(0, A, 0).Vector() * D; G->Water(Q) && G->Water(Q + FVector(900, 0, 0)) && G->Water(Q - FVector(900, 0, 0))) { W = FVector(Q.X, Q.Y, -60); break; } if (W.IsZero()) G->ResetCar(); else Car->Chassis->Teleport(FTransform(FRotator::ZeroRotator, W), 0); }
		Ph = 2; T = 0; return true;
	}
	if (Ph == 2) { if (G->Resets == R0 && T < 6) return true; if (G->Resets == R0) { ++Bad; UE_LOG(LogTemp, Display, TEXT("SA_TT %d %s 没有触发 不合格"), I, Nm[K]); ++I; Ph = 0; T = 0; return true; } First = Car->GetActorLocation(); Zs = First.Z; Mv = 0; Car->bAutoKeys = true; Car->KeyThrottle = Car->KeyBrake = 0; Ph = 3; T = 0; return true; }
	if (Ph == 3)
	{
		Mv = FMath::Max(Mv, float(FMath::Abs(P.Z - Zs))); if (T < 3) return true; const float D = FVector::Dist(First, At) / 100; bool bOnLane = false; for (const FVector& Q : L[I]) bOnLane |= FVector::Dist(Q, First) < 500; bOnLane |= FMath::PointDistToSegment(First, L[I][0], L[I][0] - (L[I][1] - L[I][0]).GetSafeNormal() * 4000) < 600;   // 往后挪可能越过测试折线的起点，仍在同一条路上
		Back += !bOnLane; Ds.Add(D);
		const bool B = G->Resets != R0 + 1 || Car->WheelsOnGround() < 4 || Mv > 3 || FSAZones::Get().Why(P) || !bOnLane; Bad += B; UE_LOG(LogTemp, Display, TEXT("SA_TT %d %s 距触发点 %.1f m 四轮 %d 高度变化 %.1f cm 平移 %.2f m 重置 %d 次 位置 %.0f %.0f %.0f%s"), I, Nm[K], D, Car->WheelsOnGround(), Mv, FVector::Dist2D(P, First) / 100, G->Resets - R0, First.X / 100, First.Y / 100, First.Z / 100, B ? TEXT(" 不合格") : TEXT("")); Ph = 4; T = 0; At = First; return true;
	}
	// 连按：每 0.5 s 再重置一次，共 4 次。每次都要往更早的点退，最后四轮着地
	if (Rep < 4) { if (T < .5f) return true; T = 0; ++Rep; G->ResetCar(); return true; } if (T < 1) return true;
	const float D = FVector::Dist(P, At) / 100; const bool B = Car->WheelsOnGround() < 4 || FSAZones::Get().Why(P) || G->Resets != R0 + 5; Bad += B; UE_LOG(LogTemp, Display, TEXT("SA_TT %d 连按 4 次 又退 %.1f m 剩 %d 点 四轮 %d%s"), I, D, G->Trail.Q.Num(), Car->WheelsOnGround(), B ? TEXT(" 不合格") : TEXT("")); ++I; Ph = 0; T = 0; return true;
}
