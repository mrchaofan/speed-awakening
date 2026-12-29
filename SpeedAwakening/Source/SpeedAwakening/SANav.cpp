#include "SANav.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace { float YawOf(const FVector2f& D) { return FMath::RadiansToDegrees(FMath::Atan2(D.Y, D.X)); } }

const TCHAR* FSAPath::Name(ETurn K) { static const TCHAR* N[] = { TEXT("直行"), TEXT("右转"), TEXT("左转"), TEXT("靠右"), TEXT("靠左"), TEXT("右后方转"), TEXT("左后方转"), TEXT("掉头"), TEXT("到达") }; return N[K]; }
FVector FSAPath::At(float X, int32* Seg) const
{
	const int32 J = FMath::Clamp(Algo::LowerBound(S, X), 1, S.Num() - 1); if (Seg) *Seg = J - 1; return FMath::Lerp(P[J - 1], P[J], FMath::Clamp((X - S[J - 1]) / FMath::Max(S[J] - S[J - 1], 1e-3f), 0.f, 1.f));
}

bool FSANet::Load()
{
	TArray<uint8> B; if (!FFileHelper::LoadFileToArray(B, *(FPaths::ProjectContentDir() / TEXT("Data/roadnet.bin"))) || B.Num() < 24 || FMemory::Memcmp(B.GetData(), "SAN1", 4)) return false;
	const uint8* Q = B.GetData() + 4; auto I = [&Q] { int32 V; FMemory::Memcpy(&V, Q, 4); Q += 4; return V; }; auto F = [&Q] { float V; FMemory::Memcpy(&V, Q, 4); Q += 4; return V; };
	const int32 NR = I(), NL = I(), NS = I(), NK = I(), NG = I(); if (NR < 1 || NL < 1 || NS < 2 || NK < 0 || NG < 0 || B.Num() != 24 + NR * 56 + NL * 16 + NS * 17 + NK * 28 + int64(NG) * 12) return false;
	for (int32 K = 0; K < NR; ++K) { FRoad& R = Roads.AddDefaulted_GetRef(); R.Name = UTF8_TO_TCHAR(reinterpret_cast<const char*>(Q)); Q += 48; R.bOne = I() != 0; R.bLoop = I() != 0; }
	LaneOf.SetNum(NS); for (int32 K = 0; K < NL; ++K) { FLane L; L.Road = I(); L.First = I(); L.Num = I(); L.bLoop = I() != 0; for (int32 J = 0; J < L.Num; ++J) LaneOf[L.First + J] = K; Lanes.Add(L); }
	P.SetNum(NS); W.SetNum(NS); for (int32 K = 0; K < NS; ++K) { const float X = F(), Y = F(), Z = F(); P[K] = FVector3f(X, Y, Z) * 100; W[K] = F() * 100; } Fl.Append(Q, NS); Q += NS;
	for (int32 K = 0; K < NK; ++K) { FLink L; L.A = I(); L.B = I(); L.Len = F() * 100; L.Cost = F() * 100; L.Kind = I(); L.G0 = I(); L.GN = I(); Links.Add(L); }
	Geo.SetNum(NG); for (FVector3f& G : Geo) { const float X = F(), Y = F(), Z = F(); G = FVector3f(X, Y, Z) * 100; }
	Links.StableSort([](const FLink& A, const FLink& C) { return A.A < C.A; }); Out.SetNum(NS + 1); for (int32 K = 0, J = 0; K <= NS; ++K) { while (J < NK && Links[J].A < K) ++J; Out[K] = J; } return true;
}
SIZE_T FSANet::Bytes() const { return Roads.GetAllocatedSize() + Lanes.GetAllocatedSize() + Links.GetAllocatedSize() + P.GetAllocatedSize() + Geo.GetAllocatedSize() + W.GetAllocatedSize() + Fl.GetAllocatedSize() + LaneOf.GetAllocatedSize() + Out.GetAllocatedSize(); }

void FSANet::Near(const FVector& C, float Band, float Lay, TArray<FNear>& O) const
{
	O.Reset(); const FVector3f Q(C); TArray<FNear, TInlineAllocator<160>> Bs; float Mn = 1e9f;
	for (int32 Pass = 0; Pass < 2 && Mn > 1e8f; ++Pass)   // 同层没有路时（停在屋顶、坑里）第二遍放宽高度，只作加权
	{
		Bs.Init({ -1, 1e9f }, Lanes.Num());
		for (int32 I = 0; I < P.Num(); ++I)
		{
			if (!(Fl[I] & 1)) continue; const float Dz = FMath::Abs(P[I].Z - Q.Z); if (Pass == 0 && Lay > 0 && Dz > Lay) continue; float D = FMath::Square(P[I].X - Q.X) + FMath::Square(P[I].Y - Q.Y); if (Pass) D += FMath::Square(Dz * 4);
			FNear& B = Bs[LaneOf[I]]; if (D < B.D) B = { I, D };
		}
		for (FNear& B : Bs) if (B.I >= 0) { B.D = FMath::Sqrt(B.D); Mn = FMath::Min(Mn, B.D); }
	}
	for (const FNear& B : Bs) if (B.I >= 0 && B.D < Mn + Band) O.Add(B);
}
int32 FSANet::Pick(const FVector2D& C, float R) const
{
	const FVector2f Q(C); int32 Best = -1, Top = -1; float D = R * R, Z = -1e9f;
	for (int32 I = 0; I < P.Num(); ++I) { if (!(Fl[I] & 1)) continue; const float E = FVector2f::DistSquared(FVector2f(P[I]), Q); if (E < D) { D = E; Best = I; } if (E < FMath::Square(W[I] * .3f) && P[I].Z > Z + 250) { Z = P[I].Z; Top = I; } else if (Top >= 0 && FMath::Abs(P[I].Z - Z) <= 250 && E < FVector2f::DistSquared(FVector2f(P[Top]), Q)) Top = I; }
	return Top >= 0 ? Top : Best;
}

TSharedPtr<FSAPath> FSANet::Find(const FVector& From, float Yaw, const FVector& To) const
{
	const double T0 = FPlatformTime::Seconds(); const int32 N = Num(); TArray<FNear> A, B; Near(From, 800, 350, A); Near(To, 800, 350, B); if (!A.Num() || !B.Num()) return nullptr;
	const FVector2f Fw(FMath::Cos(FMath::DegreesToRadians(Yaw)), FMath::Sin(FMath::DegreesToRadians(Yaw))); const FVector3f Goal(To); float Rg = 0; for (const FNear& X : B) Rg = FMath::Max(Rg, FVector3f::Dist(P[X.I], Goal));
	TArray<float> G; G.Init(1e18f, N); TArray<int32> By; By.Init(-1, N); TArray<int32> Src; Src.Init(-1, N); struct FQ { float F; int32 I; bool operator<(const FQ& O) const { return F < O.F; } }; TArray<FQ> Q; auto H = [&](int32 I) { return FMath::Max(FVector3f::Dist(P[I], Goal) - Rg, 0.f); };
	auto Push = [&](int32 I, float C, int32 From2, int32 Via) { if (C < G[I]) { G[I] = C; Src[I] = From2; By[I] = Via; Q.HeapPush({ C + H(I), I }); } };
	for (FNear X : A)   // 起点取车前方的点；朝向相反的车道要先掉头，代价按掉头算
	{
		const FVector2f D = Dir(X.I); if ((FVector2f(P[X.I]) - FVector2f(FVector3f(From)) | D) < 0) if (const int32 J = Next(X.I); J >= 0 && Fl[J] & 1) X.I = J; const float C = D | Fw; Push(X.I, X.D * 1.5f + (C < -.2f ? 25000.f : C < .5f ? 2000.f : 0.f), -1, -1);
	}
	int32 End = -1; float Best = 1e18f; TArray<uint8> Done; Done.Init(0, N);
	while (Q.Num())
	{
		FQ X; Q.HeapPop(X, EAllowShrinking::No); if (X.F >= Best) break; const int32 I = X.I; if (Done[I]) continue; Done[I] = 1;
		for (const FNear& E : B) if (E.I == I && G[I] + E.D * 1.5f < Best) { Best = G[I] + E.D * 1.5f; End = I; }
		if (const int32 J = Next(I); J >= 0 && Fl[J] & 1) Push(J, G[I] + FVector3f::Dist(P[I], P[J]) + (Fl[J] & 4 ? 150000.f : 0.f), I, -1);   // 4：这里最低的车会蹭墙或托底，有别的路就不走
		for (int32 K = Out[I]; K < Out[I + 1]; ++K) Push(Links[K].B, G[I] + Links[K].Cost, I, K);
	}
	if (End < 0) return nullptr; TArray<int32> R; for (int32 I = End; I >= 0; I = Src[I]) R.Add(I); Algo::Reverse(R);
	TSharedPtr<FSAPath> O = MakeShared<FSAPath>(); FSAPath& X = *O; X.Goal = To; TArray<TPair<int32, FIntPoint>> Used; auto Add = [&](const FVector3f& V, int32 Rd) { const FVector W3(V); if (X.P.Num()) { const float L = FVector::Dist(X.P.Last(), W3); if (L < 1) return; X.Length += L; } X.P.Add(W3); X.S.Add(X.Length); X.Road.Add(Rd); };
	for (int32 K = 0; K < R.Num(); ++K)
	{
		const int32 I = R[K], Rd = Lanes[LaneOf[I]].Road; if (const int32 V = By[I]; V >= 0 && K) { const int32 S0 = X.P.Num() - 1; for (int32 J = 1; J < Links[V].GN - 1; ++J) Add(Geo[Links[V].G0 + J], Rd); Add(P[I], Rd); Used.Add({ V, FIntPoint(S0, X.P.Num() - 1) }); X.bUTurn |= Links[V].Kind == 1; } else Add(P[I], Rd);
	}
	if (X.P.Num() < 2) { const FVector2f D = Dir(End); Add(P[End] + FVector3f(D.X, D.Y, 0) * 100, Lanes[LaneOf[End]].Road); }
	X.bUTurn |= (Dir(R[0]) | Fw) < -.2f; X.StartGap = FVector::Dist2D(From, X.P[0]); Guide(X, Used); X.Ms = (FPlatformTime::Seconds() - T0) * 1000; return O;
}

/** 转向提示：只在真有岔路或换了路名处给出；间隔很近的连线合成一个动作 */
void FSANet::Guide(FSAPath& X, const TArray<TPair<int32, FIntPoint>>& U) const
{
	auto Hd = [&](float A, float B) { return FVector2f(FVector2D(X.At(FMath::Clamp(B, 0.f, X.Length)) - X.At(FMath::Clamp(A, 0.f, X.Length)))).GetSafeNormal(); };
	for (int32 K = 0; K < U.Num();)
	{
		int32 E = K; while (E + 1 < U.Num() && X.S[U[E + 1].Value.X] - X.S[U[E].Value.Y] < 1500 && Links[U[E + 1].Key].Kind == Links[U[K].Key].Kind) ++E;
		const FLink &L0 = Links[U[K].Key], &L1 = Links[U[E].Key]; const int32 S0 = U[K].Value.X, S1 = U[E].Value.Y, La = LaneOf[L0.A]; const float Sa = X.S[S0], Sb = X.S[S1]; const bool bU = L0.Kind == 1; K = E + 1;
		const FVector2f In = S0 > 0 ? Hd(Sa - 1000, Sa) : Dir(L0.A), Ou = Sb < X.Length - 200 ? Hd(Sb, Sb + 1000) : Dir(L1.B); const float A = FRotator3f::NormalizeAxis(YawOf(Ou) - YawOf(In)); const FString& Na = Roads[Lanes[La].Road].Name; const FString& Nb = Roads[Lanes[LaneOf[L1.B]].Road].Name; const FString Nm = Na == Nb ? FString() : Nb;
		// 岔路：原车道还能往前走，或同一位置附近还有去别处的连线
		bool bFork = false; float Alt = 0; int32 J = L0.A; for (int32 T = 0; T < 8 && J >= 0; ++T) J = Next(J); if (J >= 0 && Fl[J] & 1) { bFork = true; Alt = FRotator3f::NormalizeAxis(YawOf((FVector2f(P[J]) - FVector2f(P[L0.A])).GetSafeNormal()) - YawOf(In)); }
		else for (const FLink& L : Links) if (LaneOf[L.A] == La && L.Kind == 0 && FMath::Abs(L.A - L0.A) < 9 && LaneOf[L.B] != LaneOf[L0.B]) { bFork = true; Alt = FRotator3f::NormalizeAxis(YawOf(Dir(L.B)) - YawOf(In)); break; }
		if (!bFork && Nm.IsEmpty() && !bU) continue; FSAPath::ETurn T; const float Ab = FMath::Abs(A);
		if (bU || Ab > 155) T = FSAPath::UTurn; else if (Ab > 112) T = A > 0 ? FSAPath::SharpRight : FSAPath::SharpLeft; else if (Ab > 32) T = A > 0 ? FSAPath::Right : FSAPath::Left; else if (bFork && FMath::Abs(A - Alt) > 7) T = A > Alt ? FSAPath::KeepRight : FSAPath::KeepLeft; else if (bFork && !Nm.IsEmpty()) T = FSAPath::Straight; else continue;
		X.Turns.Add({ Sa, T, Nm });
	}
	X.Turns.Add({ X.Length, FSAPath::Arrive, FString() });
}
