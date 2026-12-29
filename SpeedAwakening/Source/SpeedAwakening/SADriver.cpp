#include "SADriver.h"
#include "SACar.h"
#include "Engine/World.h"

const TArray<float>& FSADriver::Rough(const FSARoute& Rt, const UWorld* W)
{
	static TMap<uint32, TArray<float>> All; const uint32 K = HashCombine(GetTypeHash(Rt.Num()), GetTypeHash(FMath::RoundToInt(Rt.Length))); if (const auto* X = All.Find(K)) return *X;
	TArray<float>& L = All.Add(K); L.Init(95, Rt.Num()); TArray<float> H; TArray<int32> At; FHitResult Ht;
	for (int32 I = 0; I < Rt.Num(); ++I) { const FVector A = Rt.Pos[I], B = Rt.Pos[(I + 1) % Rt.Num()]; const int32 N = FMath::Max(1, FMath::RoundToInt(FVector::Dist(A, B) / 50)); for (int32 U = 0; U < N; ++U) { const FVector X = FMath::Lerp(A, B, float(U) / N); H.Add(W->LineTraceSingleByChannel(Ht, X + FVector(0, 0, 120), X - FVector(0, 0, 200), ECC_Visibility) ? Ht.ImpactPoint.Z : X.Z); At.Add(I); } }
	for (int32 U = 3; U + 3 < H.Num(); ++U) if (const float Ds = FMath::Abs((H[U + 3] - H[U]) - (H[U] - H[U - 3])) / 150; Ds > .035f) L[At[U]] = FMath::Min(L[At[U]], FMath::Max(1.3f / Ds, 5.f)); return L;
}

void FSADriver::Toward(ASACar& C, const FVector& Aim0, float Want)
{
	const auto& S = C.Sim(); const float Wet = USAChassis::RoadGrip, Mu = float(S.s.mu[0] * S.grip) * Wet, V = FMath::Max(float(C.GetVelocity().Size()) / 100, 1.f);
	const FVector Aim = Aim0 - C.GetActorLocation() - C.GetVelocity() * .11f; const float Ya = FMath::DegreesToRadians(C.GetActorRotation().Yaw) + float(S.yaw) * .11f, Cy = FMath::Cos(Ya), Sy = FMath::Sin(Ya); const FVector2D L((Aim.X * Cy + Aim.Y * Sy) / 100, (Aim.Y * Cy - Aim.X * Sy) / 100);
	const float Kappa = 2 * L.Y / FMath::Max(L.X * L.X + L.Y * L.Y, 1.), Q = FMath::Clamp(Kappa * V * V / (Mu * 9.81f) + .213f * (Kappa * V - float(S.yaw)) - .10f * float(S.dBeta), -.835f, .835f), Al = .105f * FMath::Tan(FMath::Asin(Q) / 1.38f) / FMath::Tan(PI / 2 / 1.38f), Geo = FMath::Atan(S.s.wb() * Kappa), Bw = FMath::Clamp((V - 4) / 4, 0.f, 1.f);
	const double Ws = FMath::Clamp(FMath::Lerp(Geo, float(S.frontDir) * 1.04f + float(S.dBeta) * .023f + Al, Bw), -float(S.s.maxLock), float(S.s.maxLock)); C.KeySteer = L.X < 0 && V < 6 ? FMath::Sign(L.Y) * .999f : float(sa::steerStick(Ws, C.Chassis->Drv, sa::telemetry(S)));
	// 踏板：按摩擦圆剩下的份额给，其余交给牵引力控制与防抱死
	const float Ly = FMath::Clamp(FMath::Max(float(FMath::Abs(S.ayG)) / Mu, V > 5 ? FMath::Abs(Q) : 0.f) * 1.05f, 0.f, 1.f), Room = FMath::Sqrt(1 - Ly * Ly), Rear = V > 4 ? FMath::Abs(FMath::Atan2(float(S.vy - S.s.b * S.yaw), FMath::Abs(float(S.vx)))) : 0; float T = V < Want ? FMath::Clamp((Want - V) * .6f + .25f, 0.f, 1.f) * FMath::Clamp(.35f + Room, 0.f, 1.f) : 0, B = V > Want + .5f ? FMath::Clamp((V - Want) * .35f, .15f, .85f) * FMath::Max(Room, .25f) : 0;
	if (Rear > .20f) { T *= .2f; B *= .3f; } C.KeyThrottle = T; C.KeyBrake = B;
}

void FSADriver::Race(ASACar& C, float Dt, const TArray<FNear>& Near)
{
	if (!R || (Clock += Dt) < .1f) return; Clock = 0; const FVector P = C.GetActorLocation(); const int32 N = R->Num(); Idx = R->Nearest(P, Idx); const auto& S = C.Sim(); const float Wet = USAChassis::RoadGrip, Mu = float(S.s.mu[0] * S.grip) * Wet, V = FMath::Max(float(C.GetVelocity().Size()) / 100, 1.f);
	if (Lim.Num() != N)
	{
		const TArray<float>& Rg = Rough(*R, C.GetWorld()); Lim.SetNum(N); for (int32 J = 0; J < N; ++J)
		{
			float Vl = 95; for (float W : { 900.f, 1500.f }) { const FVector P0 = R->Pos[R->Ahead(J, R->Length - W)], P1 = R->Pos[J], P2 = R->Pos[R->Ahead(J, W)], A = (P1 - P0) / 100, B = (P2 - P1) / 100; const float La = A.Size2D(), Lb = B.Size2D(); if (La < 1 || Lb < 1) continue; const float Kh = FMath::Abs(FMath::FindDeltaAngleRadians(FMath::Atan2(A.Y, A.X), FMath::Atan2(B.Y, B.X))) / ((La + Lb) / 2), Kv = (A.Z / La - B.Z / Lb) / ((La + Lb) / 2); Vl = FMath::Min(Vl, FMath::Sqrt(.72f * Mu * 9.81f / FMath::Max(Kh, 1e-4f))); Vl = FMath::Min(Vl, FMath::Sqrt(.6f * 9.81f / FMath::Max(Kv, 1e-4f))); }
			Lim[J] = FMath::Min(Vl, Rg[J]);
		}
	}
	// 前方的车：比自己慢就从空的一侧超，超不过就跟着
	float Goal = Bias, Cap = 1e3f, Best = 1e9f; const float Hw0 = R->Width[Idx] / 200, Mine = R->Lateral(Idx, P) / 100;
	for (const FNear& X : Near)
	{
		const int32 J = R->Nearest(X.P, Idx); int32 Dj = J - Idx; if (Dj < -N / 2) Dj += N; if (Dj > N / 2) Dj -= N; const float D = Dj * R->Length / N / 100, La = R->Lateral(J, X.P) / 100, Vo = float(X.V | R->Dir(J)) / 100, Hw = R->Width[J] / 200; if (FMath::Abs(X.P.Z - R->Pos[J].Z) > 400 || FMath::Abs(La) > Hw + 1) continue;
		if (FMath::Abs(D) < 5.5f) { if (FMath::Abs(La - Mine) < 3.2f) { Goal = FMath::Clamp(Mine + (Mine > La ? 1.f : -1.f) * 1.2f, 1.6f - Hw0, Hw0 - 1.6f); if (D > .5f && FMath::Abs(La - Mine) < 2.5f) Cap = FMath::Min(Cap, FMath::Max(Vo - 1.5f, 3.f)); } continue; }   // 并排：各让一点，落后的那辆收一点，不硬挤
		if (D < 0 || D > FMath::Clamp((V - Vo) * 4.f, 14.f, 70.f) || D > Best || Vo > V + 2) continue; Best = D; Goal = FMath::Clamp(La > 0 ? La - 2.7f : La + 2.7f, 1.3f - Hw, Hw - 1.3f); if (FMath::Abs(La - Goal) < 2.1f || (D < 12 && FMath::Abs(La - Mine) < 1.9f)) Cap = FMath::Max(Vo, 0.f) + FMath::Sqrt(2 * 4.f * FMath::Max(D - 7.f, 0.f));
	}
	Side = FMath::Clamp(Side + FMath::Clamp(Goal - Side, -.35f, .35f), 1.6f - Hw0, Hw0 - 1.6f);   // 横移每 0.1 秒最多 35 cm
	const int32 Tj = R->Ahead(Idx, FMath::Clamp(4.5f + V * .71f, 7.f, 38.8f) * 100); const float Sd = FMath::Clamp(Side, 1.6f - R->Width[Tj] / 200, R->Width[Tj] / 200 - 1.6f) * 100;
	const float Gk = FMath::Sqrt(FMath::Min(Mu, 1.15f)); float Tgt = 1e3f; for (float D = 0; D < 180; D += 6) { const int32 J = R->Ahead(Idx, D * 100); const float Vt = .85f * FMath::Min(R->Speed[J] * Pace * Gk, Lim[J] * Pace / .85f), Gr = D > 1 ? float(R->Pos[J].Z - R->Pos[Idx].Z) / (D * 100) : 0; Tgt = FMath::Min(Tgt, FMath::Sqrt(Vt * Vt + 2 * FMath::Max(3.5f * Mu + 9.81f * Gr, 1.5f) * FMath::Max(D - .30f * V, 0.f))); }
	Toward(C, R->Pos[Tj] + FVector::CrossProduct(FVector::UpVector, R->Dir(Tj)).GetSafeNormal() * Sd, FMath::Min(Tgt, Cap));
}
