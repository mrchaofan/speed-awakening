// 自由驾驶的玩法。判定全部用车的真实位置、速度和离地状态，不改动车辆动力学；警车与对手车是同一套物理的真车。
#include "SAStreet.h"
#include "SASpots.h"
#include "SACar.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SARace.h"
#include "SASave.h"
#include "SASettings.h"
#include "CanvasItem.h"
#include "Components/PointLightComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Font.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"
#include "SAMap.h"
#include "UnrealClient.h"
#include "SADriver.h"

namespace
{
	const FLinearColor Cy(.2f, .9f, 1), Wh(1, 1, 1), Mg(1, .25f, .6f), Am(1, .72f, .1f), Gd(.3f, 1, .55f), Gr(.75f, .78f, .8f), Rd(1, .18f, .14f);
	struct FMb { TArray<FVector> V, N; TArray<int32> F; TArray<FVector2D> U; TArray<FColor> C; };
	/** 实心灯体：材质按 UV.y=1 当灯芯 */
	void Tri(FMb& M, const FVector& A, const FVector& B, const FVector& C, FColor K) { const FVector N = FVector::CrossProduct(B - A, C - A).GetSafeNormal(); for (const FVector& X : { A, B, C }) { M.F.Add(M.V.Num()); M.V.Add(X); M.N.Add(N); M.U.Add(FVector2D(.5, 1)); M.C.Add(K); } }
	void Box(FMb& M, const FVector& C, const FVector& H, FColor K) { const FVector S[6] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } }; for (const FVector& N : S) { const FVector A = FMath::Abs(N.Z) > .5 ? FVector::XAxisVector : FVector::ZAxisVector, B = FVector::CrossProduct(N, A); auto P = [&](float X, float Y) { return C + (N + A * X + B * Y) * H; }; Tri(M, P(-1, -1), P(1, -1), P(1, 1), K); Tri(M, P(-1, -1), P(1, 1), P(-1, 1), K); } }
	/** 灯笼：八棱鼓形，上下两圈收口，中段洪崖洞檐灯的暖金，盖和穗用品红 */
	void Lantern(FMb& M) { const float Rz[][2] = { { 14, 46 }, { 30, 34 }, { 36, 0 }, { 30, -34 }, { 14, -46 } }; for (int32 J = 0; J < 4; ++J) for (int32 I = 0; I < 8; ++I) { auto P = [&](int32 A, int32 K) { const float T = A * PI / 4; return FVector(FMath::Cos(T) * Rz[K][0], FMath::Sin(T) * Rz[K][0], Rz[K][1]); }; const FColor K = J == 0 || J == 3 ? FColor(255, 62, 140) : FColor(255, 160, 52); Tri(M, P(I, J), P(I + 1, J), P(I + 1, J + 1), K); Tri(M, P(I, J), P(I + 1, J + 1), P(I, J + 1), K); } Box(M, FVector(0, 0, 54), FVector(3, 3, 9), FColor(255, 62, 140)); Box(M, FVector(0, 0, -62), FVector(2.5, 2.5, 17), FColor(255, 62, 140)); }
	UProceduralMeshComponent* Make(AActor* O, USceneComponent* To, const FMb& M, UMaterialInstanceDynamic*& Mid, float Cull)
	{
		auto* C = NewObject<UProceduralMeshComponent>(O); C->SetMobility(EComponentMobility::Movable); C->SetupAttachment(To); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetCastShadow(false); C->bReceivesDecals = false; C->SetAffectDynamicIndirectLighting(false); C->SetCullDistance(Cull); C->RegisterComponent(); C->CreateMeshSection(0, M.V, M.F, M.N, M.U, M.C, TArray<FProcMeshTangent>(), false);
		if (UMaterialInterface* Mt = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Race/M_RaceNeon.M_RaceNeon"))) { Mid = UMaterialInstanceDynamic::Create(Mt, O); C->SetMaterial(0, Mid); } return C;
	}
	constexpr float Crumb = 250;   // 玩家轨迹每 2.5 米记一点
}

// ---------------------------------------------------------------- 漂移计分

/** 不判断“在不在漂移”：每一帧按后轮越过峰值的程度（物理层的 slide）连续计分，滑得少得分就少。连续 1.1 s 几乎不滑才入账 */
float FSADriftScore::Tick(const ASACar& C, float Dt)
{
	const auto& M = C.Sim(); const float V = float(FMath::Sqrt(M.vx * M.vx + M.vy * M.vy)), A = FMath::Abs(float(FMath::Atan2(M.vy, FMath::Abs(M.vx)))) * 57.3f; const int32 H = C.WallHits + C.CarHits; const bool bHit = H != Hits; Hits = H;
	if (bHit && Live > 0) { bLost = Live >= 60; Live = Idle = T = Shown = 0; Mult = 1; EndT = C.GetWorld()->GetTimeSeconds(); return 0; }
	const float W = C.WheelsOnGround() >= 3 ? float(M.slide * sa::smooth((V - 6) / 4) * sa::sat(M.vx / 4)) : 0; Angle = W > .05f ? A : 0; if (Live <= 0) { T = Idle = 0; Mult = 1; }
	if (W > 0) { T += Dt * W; Mult = FMath::Min(1 + T / 4, 5.f); Live += FMath::Min(A, 55.f) * V * .10f * Mult * W * Dt; if (Live >= 60) bLost = false; }
	Idle = FMath::Max(0.f, Idle + Dt * (1 - 4 * W)); if (Live <= 0 || Idle <= 1.1f) return 0;
	const float S = FMath::RoundToFloat(Live); Live = 0; if (S < 60) return 0; Total += S; Best = FMath::Max(Best, S); Shown = S; EndT = C.GetWorld()->GetTimeSeconds(); return S;
}

// ---------------------------------------------------------------- 资料与画面

USAStreet* USAStreet::Of(const UObject* W) { const UWorld* X = W ? W->GetWorld() : nullptr; return X ? X->GetSubsystem<USAStreet>() : nullptr; }
bool USAStreet::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && (USARace::Wanted() || FCString::Stristr(FCommandLine::Get(), TEXT("-SAStreetTest"))) && Super::ShouldCreateSubsystem(Outer); }
ASAGameMode* USAStreet::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
FString USAStreet::Key(const FSAAct& A) { static const TCHAR* N[] = { TEXT("trap"), TEXT("zone"), TEXT("jump"), TEXT("item") }; return FString(N[A.Kind]) + TEXT(":") + A.Name; }
int32 USAStreet::NumItems() const { int32 N = 0; for (const FSAAct& A : L) N += A.Kind == FSAAct::Item; return N; }
int32 USAStreet::GotItems() const { int32 N = 0; for (const FSAAct& A : L) N += A.Kind == FSAAct::Item && FSASave::Get().Mark(Key(A)) > 0; return N; }
/** 0~3 星 */
int32 USAStreet::Star(const FSAAct& A, float V) const { const float G = A.Goal; return V >= G ? 3 : V >= G * .85f ? 2 : V >= G * .65f ? 1 : 0; }

void USAStreet::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); TArray<FString> T, Q; FFileHelper::LoadFileToStringArray(T, *(FPaths::ProjectContentDir() / TEXT("Data/acts.txt")));
	for (const FString& X : T)
	{
		Q.Reset(); X.ParseIntoArrayWS(Q); if (Q.Num() < 5 || Q[0].StartsWith(TEXT("#"))) continue; FSAAct A; A.Name = Q[1]; A.P = FVector(FCString::Atof(*Q[2]), FCString::Atof(*Q[3]), FCString::Atof(*Q[4])); auto F = [&](int32 I) { return Q.IsValidIndex(I) ? FCString::Atof(*Q[I]) : 0.f; }; A.D = FRotator(0, F(5), 0).Vector(); A.R = FVector(-A.D.Y, A.D.X, 0); A.W = F(6);
		if (Q[0] == TEXT("trap")) { A.Kind = FSAAct::Trap; A.Goal = F(7); } else if (Q[0] == TEXT("jump")) { A.Kind = FSAAct::Jump; A.Goal = Q.IsValidIndex(8) ? F(8) : 20; A.B = int32(F(7)); } else if (Q[0] == TEXT("item")) A.Kind = FSAAct::Item; else { A.Kind = FSAAct::Drift; A.Route = int32(F(7)); A.A = int32(F(8)); A.B = int32(F(9)); A.Goal = FMath::RoundToFloat(F(10) * 4 / 10) * 10; } L.Add(A);
	}
	if (!L.Num()) { UE_LOG(LogTemp, Error, TEXT("SA_STREET acts.txt 读取失败")); return; } if (!Game()) return;
	FActorSpawnParameters P; P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; Holder = W.SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, P); auto* Rt = NewObject<USceneComponent>(Holder); Rt->SetMobility(EComponentMobility::Movable); Holder->SetRootComponent(Rt); Rt->RegisterComponent();
	for (const FSAAct& A : L)
	{
		FMb M; UMaterialInstanceDynamic* D = nullptr; const FColor K = A.Kind == FSAAct::Trap ? FColor(60, 225, 255) : A.Kind == FSAAct::Drift ? FColor(255, 62, 140) : FColor(255, 160, 52);
		if (A.Kind == FSAAct::Item) Lantern(M); else for (int32 S : { -1, 1 }) { const FVector B = FVector(0, S * (A.W / 2 + 45), 0); Box(M, B + FVector(0, 0, 95), FVector(5, 5, 95), K); Box(M, B + FVector(0, 0, 205), FVector(9, 24, 13), FColor(255, 246, 225)); if (A.Kind == FSAAct::Drift) Box(M, B + FVector(0, 0, 150), FVector(8, 8, 8), FColor(255, 246, 225)); if (A.Kind == FSAAct::Jump) for (int32 J = 0; J < 3; ++J) Box(M, B + FVector(-20 - 26 * J, 0, 40), FVector(4, 14, 24 - 6 * J), FColor(255, 246, 225)); }
		auto* C = Make(Holder, Rt, M, D, A.Kind == FSAAct::Item ? 26000 : 32000); C->SetWorldLocationAndRotation(A.P + FVector(0, 0, A.Kind == FSAAct::Item ? 120 : 0), FRotator(0, FMath::RadiansToDegrees(FMath::Atan2(A.D.Y, A.D.X)), 0)); if (D) D->SetScalarParameterValue(TEXT("Amt"), .9f); Pm.Add(C); Mi.Add(D);
	}
}
void USAStreet::Say(const FString& A, const FString& B, const FLinearColor& C) { M1 = A; M2 = B; Mc = C; MsgT = GetWorld()->GetTimeSeconds(); UE_LOG(LogTemp, Display, TEXT("SA_STREET %s | %s"), *A, *B); }

void USAStreet::Show(float Dt)
{
	const USARace* R = USARace::Of(this); const bool bOn = !(R && R->bRacing) && FSASettings::Get().bStreet; Spin += Dt * 55; for (int32 I = 0; I < Pm.Num(); ++I) if (Pm[I]) { const bool b = bOn && !(L[I].Kind == FSAAct::Item && FSASave::Get().Mark(Key(L[I])) > 0); if (Pm[I]->IsVisible() != b) Pm[I]->SetVisibility(b); if (b && L[I].Kind == FSAAct::Item && FVector::DistSquared(L[I].P, Last) < FMath::Square(26000.)) Pm[I]->SetWorldLocationAndRotation(L[I].P + FVector(0, 0, 120 + 10 * FMath::Sin(FMath::DegreesToRadians(Spin * 2 + I * 40))), FRotator(0, Spin + I * 33, 0)); }
}

// ---------------------------------------------------------------- 判定

void USAStreet::Tick(float Dt)
{
	Super::Tick(Dt); ASAGameMode* G = Game(); if (!G || !G->Car || !G->bPlaced || GetWorld()->IsPaused() || !L.Num() || Dt <= 0) return; ASACar* C = G->Car; Test(Dt); const USARace* R = USARace::Of(this); const bool bRace = R && R->bRacing, bOff = G->bAttract || C->bGarage || C->bFrozen || C->bViewLock;
	if (bOff || bRace) { if (Chase != EChase::None) EndChase(false); if (bOff) { Drift.Reset(); Drift.Hits = C->WallHits + C->CarHits; bLast = false; Zone = -1; Show(Dt); return; } }
	if (const float S = Drift.Tick(*C, Dt); S > 0 && Zone >= 0) ZoneS += S; if (!bRace) Free(Dt); Show(Dt); Last = C->GetActorLocation(); bLast = true;
}
void USAStreet::Free(float Dt)
{
	ASAGameMode* G = Game(); ASACar* C = G->Car; const FVector P = C->GetActorLocation(), V = C->GetVelocity(); FSASave& Sv = FSASave::Get(); if (!FSASettings::Get().bStreet) { if (Chase != EChase::None) EndChase(false); return; } const bool bMove = bLast && FVector::DistSquared(P, Last) < FMath::Square(600.);
	const float Kmh = float(V.Size()) * .036f; auto Stars = [](int32 N) { return FString(N > 0 ? TEXT("★") : TEXT("☆")) + (N > 1 ? TEXT("★") : TEXT("☆")) + (N > 2 ? TEXT("★") : TEXT("☆")); };
	auto Put = [&](const FSAAct& A, float X) { const float B = Sv.Mark(Key(A)); if (X > B) { Sv.SetMark(Key(A), X); return B > 0; } return false; };
	for (int32 I = 0; I < L.Num(); ++I)
	{
		const FSAAct& A = L[I]; if (FVector::DistSquared(A.P, P) > 6000. * 6000.) continue;
		if (A.Kind == FSAAct::Item) { if (FVector::Dist2D(A.P, P) < 330 && FMath::Abs(A.P.Z - P.Z) < 300 && Sv.Mark(Key(A)) <= 0) { Sv.SetMark(Key(A), 1); Say(TEXT("收集霓虹灯笼"), FString::Printf(TEXT("%d / %d"), GotItems(), NumItems()), Am); } continue; }
		const double S0 = (Last - A.P) | A.D, S1 = (P - A.P) | A.D; const bool bIn = FMath::Abs((P - A.P) | A.R) < A.W / 2 + 120 && FMath::Abs(P.Z - A.P.Z) < 350, bX = bMove && bIn && ((S0 < 0) != (S1 < 0));
		if (A.Kind == FSAAct::Trap && bX && Kmh > 20) { const float Was = Sv.Mark(Key(A)); const bool bNew = Put(A, Kmh); const int32 N = Star(A, Kmh); Say(FString::Printf(TEXT("%s   %.0f km/h   %s"), *A.Name, Kmh, *Stars(N)), Was > 0 ? (bNew ? FString::Printf(TEXT("新纪录，比原来快 %.0f km/h"), Kmh - Was) : FString::Printf(TEXT("最佳 %.0f km/h"), Was)) : FString::Printf(TEXT("三星要 %.0f km/h"), A.Goal), N == 3 ? Gd : Cy); if (N >= 2) Heat += N == 3 ? 1.f : .5f; }
		else if (A.Kind == FSAAct::Drift && bX && S1 >= 0 && (V | A.D) > 300 && Zone < 0) { Zone = I; ZoneS = ZoneT = 0; ZoneI = A.A; Say(A.Name + TEXT("   漂移区开始"), FString::Printf(TEXT("三星要 %.0f 分"), A.Goal), Mg); }
		else if (A.Kind == FSAAct::Jump && Jp < 0 && FVector::Dist2D(A.P, P) < 1500) { Jp = I; JumpArm = 3; }
	}
	if (Zone >= 0)
	{
		const FSAAct& A = L[Zone]; const USARace* Rc = USARace::Of(this); const FSARoute* Rt = Rc ? Rc->Data(A.Route) : nullptr; ZoneT += Dt; bool bEnd = !Rt || ZoneT > 90, bBad = bEnd; if (Rt) { const int32 J = Rt->Nearest(P, ZoneI, 20); ZoneI = J; const int32 N = Rt->Num(), Dn = (J - A.A + N) % N, Ln = (A.B - A.A + N) % N; if (Dn >= Ln && Dn < N / 2) bEnd = true; if (FVector::Dist2D(P, Rt->Pos[J]) > Rt->Width[J] / 2 + 900 || (Dn > N / 2 && N - Dn > 8)) bEnd = bBad = true; }
		if (bEnd && (bBad || Drift.Live <= 0)) { const float S = ZoneS + (bBad ? 0 : Drift.Live); if (bBad) Say(A.Name + TEXT("   已离开漂移区"), TEXT("这次不计分"), Gr); else { const float Was = Sv.Mark(Key(A)); Put(A, S); Say(FString::Printf(TEXT("%s   %.0f 分   %s"), *A.Name, S, *Stars(Star(A, S))), Was > 0 ? FString::Printf(TEXT("%s %.0f"), S > Was ? TEXT("新纪录，原来") : TEXT("最佳"), Was) : FString::Printf(TEXT("三星要 %.0f 分"), A.Goal), S >= A.Goal ? Gd : Mg); } Zone = -1; }
	}
	if (!bMove) { Jp = -1; bAir = false; }   // 重置或传送：这次飞跃不算
	if (Jp >= 0)
	{
		const bool bUp = C->WheelsOnGround() == 0; if (bUp && !bAir) { bAir = true; JA = P; AirT = 0; JumpV = Kmh; } if (bAir) AirT += Dt; JumpArm -= Dt;
		if (bAir && !bUp && C->WheelsOnGround() >= 2) { bAir = false; const float D = float(FVector::Dist2D(JA, P)) / 100; if (AirT > .22f && D > 3 && C->GetActorUpVector().Z > .7f) { const FSAAct& A = L[Jp]; const float Was = Sv.Mark(Key(A)); Put(A, D); Say(FString::Printf(TEXT("%s   飞跃 %.1f m   %s"), *A.Name, D, *Stars(Star(A, D))), Was > 0 ? FString::Printf(TEXT("最佳 %.1f m"), FMath::Max(Was, D)) : FString::Printf(TEXT("离地 %.1f 秒，起跳 %.0f km/h"), AirT, JumpV), Star(A, D) == 3 ? Gd : Am); Jp = -1; } }
		if (!bAir && JumpArm < 0 && Jp >= 0) Jp = -1;
	}
	Police(Dt);
}

// ---------------------------------------------------------------- 警车

bool USAStreet::Siren(const FVector& Ear, FVector& P, FVector& V) const { double B = 1e18; for (const auto& X : Cop) if (X.IsValid()) if (const double D = FVector::DistSquared(X->GetActorLocation(), Ear); D < B) { B = D; P = X->GetActorLocation() + FVector(0, 0, 130); V = X->GetVelocity(); } return B < 1e17 && Chase == EChase::On; }
void USAStreet::Call(int32 N, const TCHAR* Why) { if (Chase != EChase::None || !FSASettings::Get().bPolice) return; Chase = EChase::Coming; Coming = 2.5f; Want = FMath::Clamp(N, 1, 3); Evade = Hold = ChaseT = 0; Say(TEXT("警车出动"), Why, Rd); }
void USAStreet::EndChase(bool bSay) { for (auto& X : Cop) if (X.IsValid()) X->Destroy(); Cop.Reset(); Cs.Reset(); Chase = EChase::None; Heat = Evade = Hold = 0; Want = 0; CoolT = 20; if (bSay) Say(TEXT("追逐结束"), FString(), Gr); }
/** 在玩家身后 120~200 米（找不到再远些）、玩家自己开过的路上，找一处看不见的空位放车 */
bool USAStreet::Spawn(int32 I)
{
	ASAGameMode* G = Game(); ASACity* Ct = nullptr; if (TActorIterator<ASACity> X(GetWorld()); X) Ct = *X; const int32 N = Tr.Num(); const FVector Me = G->Car->GetActorLocation();
	for (int32 K = 48; K < 200; K += 2)   // 先找近的；停在发卡弯旁时近处都看得见或离得太近，再沿轨迹往回找
	{
		const int32 J = N - 1 - K; if (J < 2) return false; const FVector P = Tr[J].P, D = (Tr[J + 1].P - Tr[J - 1].P).GetSafeNormal2D(); if (D.IsNearlyZero() || FVector::Dist(P, Me) < 7000 || (K >= 80 && FVector::Dist(P, Me) > 20000) || (Ct && Ct->Seen(P + FVector(0, 0, 80), 300))) continue; FTransform T; if (!G->Car->Settle(P, FMath::RadiansToDegrees(FMath::Atan2(D.Y, D.X)), T) || !G->Vacant(T, 700)) continue;
		if (Cop.IsValidIndex(I) && Cop[I].IsValid()) { ASACar* C = Cop[I].Get(); FTransform T2; if (C->Settle(P, T.Rotator().Yaw, T2)) T = T2; C->ResetTo(T); C->Chassis->Teleport(T, Tr[J].V * .8f); C->bParked = false; Cs[I].Ti = J; Cs[I].Stuck = Cs[I].Far = Cs[I].Push = Cs[I].Back = 0; return true; }
		// 按玩家车的档次派车：普桑、V60、Evo、GT-R
		static const TCHAR* Id[] = { TEXT("r35"), TEXT("evo9"), TEXT("v60"), TEXT("santana") }; const USARace* R = USARace::Of(this); const int32 Cl = FMath::Clamp(R ? R->ClassOf(R->CarId()) : 2, 0, 3); TArray<int32> Kit; Kit.SetNumZeroed(Slot_Num); Kit[Slot_Paint] = 1; ASACar* C = ASACar::SpawnNpc(GetWorld(), Id[Cl], Kit, T); if (!C) return false; C->Chassis->Teleport(T, Tr[J].V * .8f); C->bParked = false; C->SetLamps(G->bNight);
		FCop Q; Q.Ti = J; const FBox B = C->Chassis->CalcBounds(FTransform::Identity).GetBox(); const float Z = FMath::Min(C->Vis->Spec().H * 100 + 5, float(B.Max.Z) + 5); for (int32 S = 0; S < 2; ++S) { FMb M; Box(M, FVector(-10, S ? 32 : -32, Z), FVector(11, 28, 5.5), S ? FColor(255, 24, 24) : FColor(30, 70, 255)); UMaterialInstanceDynamic* Mid = nullptr; Q.Bar[S] = Make(C, C->Vis, M, Mid, 60000); Q.Bm[S] = Mid; }
		Q.Pl = NewObject<UPointLightComponent>(C); Q.Pl->SetupAttachment(C->Vis); Q.Pl->SetRelativeLocation(FVector(-10, 0, Z + 30)); Q.Pl->bUseInverseSquaredFalloff = false; Q.Pl->LightFalloffExponent = 3; Q.Pl->SetAttenuationRadius(900); Q.Pl->SetCastShadows(false); Q.Pl->SetIntensity(1.6f); Q.Pl->RegisterComponent(); Cop.Add(C); Cs.Add(Q); UE_LOG(LogTemp, Display, TEXT("SA_COP 出车 %d %s 距玩家 %.0f m"), Cop.Num(), *C->NpcId, FVector::Dist(P, Me) / 100); return true;
	}
	return false;
}
void USAStreet::Police(float Dt)
{
	ASAGameMode* G = Game(); ASACar* C = G->Car; const FVector P = C->GetActorLocation(); const float V = float(C->GetVelocity().Size()) / 100;
	// 轨迹：警车沿着它追，所以不会钻楼、不会跳层。重置或传送后从头记
	if (!Tr.Num() || FVector::DistSquared(Tr.Last().P, P) > Crumb * Crumb) { if (Tr.Num() && FVector::DistSquared(Tr.Last().P, P) > FMath::Square(2500.)) { int32 J = Tr.Num() - 1; while (J >= 0 && FVector::DistSquared(Tr[J].P, P) > FMath::Square(1500.)) --J; if (J >= 0) { Tr.SetNum(J + 1); for (FCop& Q : Cs) Q.Ti = FMath::Min(Q.Ti, J); } else { Tr.Reset(); Tr0 = 0; for (FCop& Q : Cs) { Q.Ti = 0; Q.Far = 1e3f; } } } /* 手动重置落在自己开过的路上：截到那一点，警车接着追 */ if (C->WheelsOnGround() >= 2) Tr.Add({ P, V * 100 }); if (Tr.Num() > 1200) { Tr.RemoveAt(0, 600); for (FCop& Q : Cs) Q.Ti = FMath::Max(Q.Ti - 600, 0); } }
	if (!FSASettings::Get().bPolice) { if (Chase != EChase::None) EndChase(false); Heat = 0; return; }
	if (Chase == EChase::None) { CoolT = FMath::Max(CoolT - Dt, 0.f); if (Hits0 != C->CarHits && V > 6) Heat += .5f; Hits0 = C->CarHits; Heat = FMath::Max(Heat - Dt * .012f, 0.f); if (Heat >= 1 && CoolT <= 0) Call(1 + int32(Heat > 1.8f), TEXT("超速或肇事被拍到。甩开它，不然它会一直撞你")); return; }
	if (Chase == EChase::Away && (Hold -= Dt) < 0) { EndChase(false); return; }
	if (Chase == EChase::Coming) { if ((Coming -= Dt) < 0) { bool b = Spawn(Cop.Num()); if (b) { Chase = EChase::On; Coming = 4; } else Coming = .7f; if (!b && (ChaseT += Dt + .7f) > 60) EndChase(false); } return; }
	ChaseT += Dt; if (Cop.Num() < Want && (Coming -= Dt) < 0) Coming = Spawn(Cop.Num()) ? 6 : 1; if (ChaseT > 75 && Want < 2) Want = 2; if (ChaseT > 150 && Want < 3) Want = 3;
	// 贴近后只看得到玩家本人，看不到前面的弯：玩家正在转多急的弯，警车就只按那个弯能过的速度冲，不然会冲出去撞墙
	const float Kp = V > 4 ? FMath::Min(FMath::Abs(float(C->Sim().yaw)) / V, .2f) : 0; auto BendV = [&](const ASACar& X) { return Kp < .008f ? 99.f : FMath::Max(FMath::Sqrt(.75f * float(X.Sim().s.mu[0] * X.Sim().grip) * USAChassis::RoadGrip * 9.81f / Kp), V + 1.5f); };
	Flash += Dt; const bool bA = FMath::Fmod(Flash, .5f) < .25f; const float St = FMath::Fmod(Flash, .125f) < .08f ? 1.f : .15f; float Near = 1e9f;
	for (int32 I = 0; I < Cop.Num(); ++I) if (ASACar* X = Cop[I].Get())
	{
		FCop& Q = Cs[I]; const FVector Xp = X->GetActorLocation(); const float D = float(FVector::Dist(Xp, P)) / 100, Vx = float(X->GetVelocity().Size()) / 100;
		if (X->Chassis->Hp <= 0) { X->bWreck = true; for (auto* B : Q.Bm) if (B) B->SetScalarParameterValue(TEXT("Amt"), 0); if (Q.Pl) Q.Pl->SetIntensity(0); if ((Q.Clock += Dt) > .5f && GetWorld()->GetTimeSeconds() - X->Chassis->DeadAt > 2.5) { Q.Clock = 0; Spawn(I); } continue; }   // 撞毁的警车：从后方看不见的路上重新出车
		Near = FMath::Min(Near, D); for (int32 S = 0; S < 2; ++S) if (Q.Bm[S]) Q.Bm[S]->SetScalarParameterValue(TEXT("Amt"), (S == 1) == bA ? St : .12f); if (Q.Pl) { Q.Pl->SetLightColor(bA ? FLinearColor(1, .04f, .03f) : FLinearColor(.05f, .16f, 1)); Q.Pl->SetIntensity(1.6f * St); }
		Q.Far = D > 260 || X->GetActorUpVector().Z < .3f ? Q.Far + Dt : 0; Q.Stuck = Vx < 1.5f ? Q.Stuck + Dt : 0; if ((Q.Far > 6 || Q.Stuck > (D > 9 ? 4 : 8)) && Evade < .25f && Tr.Num() > 90 && Spawn(I)) continue;
		if ((Q.Clock += Dt) < .1f) continue; Q.Clock = 0; const int32 N = Tr.Num(); if (!N) continue; { int32 B = Q.Ti; double Bd = 1e18; for (int32 J = FMath::Max(Q.Ti - 6, 0); J < FMath::Min(Q.Ti + 50, N); ++J) if (const double E = FVector::DistSquared(Tr[J].P, Xp); E < Bd) { Bd = E; B = J; } Q.Ti = B; }
		// 近了就撞：朝玩家将要到的位置全速冲；顶住不动了就退开几米再撞，直到被甩掉。隔着墙时仍沿轨迹走
		FHitResult Wl; FCollisionQueryParams Pw(NAME_None, false, X); Pw.AddIgnoredActor(C);
		if (D < 30 && FMath::Abs(Xp.Z - P.Z) < 350 && !GetWorld()->LineTraceSingleByChannel(Wl, Xp + FVector(0, 0, 90), P + FVector(0, 0, 90), ECC_Camera, Pw))
		{
			const FVector To = (P - Xp).GetSafeNormal2D(), Vp = C->GetVelocity(); const float Cl = float((X->GetVelocity() - Vp) | To) / 100; X->bKeyHand = false; Q.Push = D < 6.5f && Cl < 1.5f ? Q.Push + .1f : 0; if (Q.Push > (Q.Stuck > 2.5f ? 1.6f : .4f) && Q.Back <= 0)   /* 前后都动不了时往前多顶一会儿 */ { Q.Back = V < 4 ? 2.2f : .9f; Q.Push = 0; }
			if (Q.Back > 0)
			{
				Q.Back -= .1f; if (V >= 4) { FSADriver().Toward(*X, P + Vp * .4f, FMath::Max(V - 5, 3.f)); continue; } if (D > 14) Q.Back = 0;
				const float A = FMath::FindDeltaAngleDegrees(X->GetActorRotation().Yaw, float(To.Rotation().Yaw)); const float Rv = float(X->GetVelocity() | -X->GetActorForwardVector()) / 100, Hl = X->Vis->Spec().L * 50; const FVector Up(0, 0, 60), Bw = -X->GetActorForwardVector(); if (GetWorld()->LineTraceSingleByChannel(Wl, Xp + Up, Xp + Up + Bw * (Hl + 120 + FMath::Max(Rv, 0.f) * 90), ECC_Camera, Pw)) { Q.Back = 0; X->KeyBrake = 0; X->KeyThrottle = .8f; continue; }   // 身后有墙就不再退，直接往前撞
				X->KeyThrottle = 0; X->KeyBrake = Rv > 5 ? 0 : .9f; X->KeySteer = FMath::Abs(A) < 4 ? 0 : FMath::Clamp(-A / 25, -.999f, .999f); continue;   // 倒车：车尾往反方向摆，车头转向玩家
			}
			FSADriver().Toward(*X, P + Vp * FMath::Clamp(D / FMath::Max(Cl, 8.f), .05f, .6f), FMath::Min(V + FMath::Clamp(6 + D * .4f, 7.f, 15.f), BendV(*X))); continue;
		}
		Q.Push = Q.Back = 0;
		X->bKeyHand = false; const float Mu = float(X->Sim().s.mu[0] * X->Sim().grip) * USAChassis::RoadGrip; const int32 La = FMath::RoundToInt(FMath::Clamp(4.5f + Vx * .71f, 7.f, 38.f) / 2.5f), Ja = FMath::Min(Q.Ti + La, N - 1); float Tg = 90;
		for (int32 K = 2; K < 56; K += 2) { const int32 J = Q.Ti + K; if (J + 4 >= N) break; const FVector A = Tr[J].P - Tr[FMath::Max(J - 4, 0)].P, B = Tr[J + 4].P - Tr[J].P; const float Ln = FMath::Max(float(A.Size2D() + B.Size2D()) / 200, 1.f), Kh = FMath::Abs(FMath::FindDeltaAngleRadians(FMath::Atan2(A.Y, A.X), FMath::Atan2(B.Y, B.X))) / Ln, Vc = FMath::Min(FMath::Sqrt(.62f * Mu * 9.81f / FMath::Max(Kh, 1e-4f)), FMath::Max(Tr[J].V / 100 * 1.12f + 3, 9.f)); Tg = FMath::Min(Tg, FMath::Sqrt(Vc * Vc + 2 * 4.2f * Mu * FMath::Max(K * 2.5f - .3f * Vx, 0.f))); }
		const int32 Nx = FMath::Min(Q.Ti + 4, N - 1); if (((Tr[Nx].P - Xp) | X->GetActorForwardVector()) < 0 && Vx < 5) Tg = FMath::Min(Tg, 6.f); Tg = FMath::Min(Tg, D < 60 ? FMath::Min(V + 9, D < 35 ? BendV(*X) : 99.f) : 90.f); FVector Aim = Tr[Ja].P;
		// 追的路上有车流挡着：往空的一侧绕过去，两侧都不空就先跟在后面，不再直接撞上去
		if (TActorIterator<ASACity> Ct(GetWorld()); Ct)
		{
			const FVector Un = (Aim - Xp).GetSafeNormal2D(), Rt(-Un.Y, Un.X, 0); TArray<TPair<FVector, FVector>> Nr; Ct->NearCars(Xp, 1200 + Vx * 220, Nr); const float Wd9 = X->Vis->Spec().W * 50, Hl9 = X->Vis->Spec().L * 50, Sd9 = Wd9 + 105 + 35; auto Fwd = [&](const TPair<FVector, FVector>& N) { return float((N.Key - Xp) | Un); }; auto Rgt = [&](const TPair<FVector, FVector>& N) { return float((N.Key - Xp) | Rt); };
			auto Hits = [&](float Off, float& Gap, float& Vf, float& Ad, float& Sl) { bool b = false; Gap = 1e9f; for (const auto& N : Nr) { const float Ln = Fwd(N), Vu = float(N.Value | Un), Rel = Vx * 100 - Vu; if (FMath::Abs(N.Key.Z - Xp.Z) > 300 || Ln < Hl9 || Ln > 700 + Hl9 + FMath::Max(Rel, 200.f) * 1.7f || FMath::Abs(Rgt(N) - Off) > Sd9) continue; if (const float Gf = Ln - Hl9 - 230; Gf < Gap) { b = true; Gap = Gf; Vf = Vu; Ad = Ln; Sl = Rgt(N); } } return b; };
			float Gf, Vf, Ad, Sl; if (Hits(0, Gf, Vf, Ad, Sl))
			{
				bool bGo = false; for (const float Off : { Sl > 0 ? Sl - Sd9 - 20 : Sl + Sd9 + 20, Sl > 0 ? Sl + Sd9 + 20 : Sl - Sd9 - 20 }) { float G2, V2, A2, S2; const FVector To = Xp + Un * FMath::Max(Ad, 700.f) + Rt * Off; if (Hits(Off, G2, V2, A2, S2) || GetWorld()->LineTraceSingleByChannel(Wl, Xp + FVector(0, 0, 70), To + FVector(0, 0, 70), ECC_Camera, Pw)) continue; Aim = To; bGo = true; break; }
				if (!bGo) Tg = FMath::Min(Tg, FMath::Sqrt(FMath::Square(FMath::Max(Vf, 0.f) / 100) + 2 * 5.f * FMath::Max(Gf - 250, 0.f) / 100));
			}
		}
		FSADriver().Toward(*X, Aim, Tg);
	}
	for (int32 I = 0; I < Cop.Num(); ++I) if (!Cop[I].IsValid()) { Cop.RemoveAt(I); Cs.RemoveAt(I--); }
	if (static const bool bTr = FParse::Param(FCommandLine::Get(), TEXT("SACopTr")); bTr) if (static float Tt = 0; (Tt += Dt) > .5f)   // 走查用：每半秒一行，查警车为什么跟丢
	{
		Tt = 0; for (int32 I = 0; I < Cop.Num(); ++I) if (const ASACar* X = Cop[I].Get()) { const FVector Lc = X->GetActorLocation() / 100; const auto& Sm = X->Sim(); UE_LOG(LogTemp, Display, TEXT("SA_COPTR %d %.1f 距 %.0f 位 %.0f %.0f %.1f 速 %.0f 侧滑 %.0f 转角 %.1f 键 %.2f 油 %.2f 刹 %.2f 里程 %d/%d 撞 %d 血 %.0f 甩 %.2f 玩家速 %.0f"), I, ChaseT, FVector::Dist(X->GetActorLocation(), P) / 100, Lc.X, Lc.Y, Lc.Z, Sm.vx * 3.6, Sm.beta * 57.3, Sm.w[0].steer * 57.3, X->KeySteer, X->KeyThrottle, X->KeyBrake, Cs[I].Ti, Tr.Num(), X->CarHits, X->Chassis->HpF() * 100, Evade, V * 3.6f); }
	}
	Evade = Near > 95 ? Evade + Dt / 11 : FMath::Max(Evade - Dt / 5, 0.f); if (Chase == EChase::Away) return; FSASave& Sv = FSASave::Get();
	if (Evade >= 1) { Chase = EChase::Away; Hold = 3; Sv.SetMark(TEXT("escape"), Sv.Mark(TEXT("escape")) + 1); Say(TEXT("甩掉了警车"), FString::Printf(TEXT("追逐 %.0f 秒   累计甩掉 %.0f 次"), ChaseT, Sv.Mark(TEXT("escape"))), Gd); Heat = 0; }
}

// ---------------------------------------------------------------- 画面上的字

void USAStreet::Hud(UCanvas* Cv, UFont* F, float U)
{
	const ASAGameMode* G = Game(); if (!G || !G->Car || G->bAttract || G->Car->bGarage) return; const FSASettings& S = FSASettings::Get(); const float W = Cv->SizeX, H = Cv->SizeY; const double Now = GetWorld()->GetTimeSeconds(); const USARace* R = USARace::Of(this); const bool bRace = R && R->bRacing;
	auto Bx = [&](float X, float Y, float Bw, float Bh, FLinearColor C) { FCanvasTileItem T(FVector2D(X, Y), GWhiteTexture, FVector2D(Bw, Bh), C); T.BlendMode = SE_BLEND_Translucent; Cv->DrawItem(T); };
	auto Txt = [&](const FString& X, float Y, float Sz, FLinearColor C) { if (S.bContrast) { float A = 0; for (const TCHAR K : X) A += K > 0x2e80 ? 1.34f : .72f; Bx(W / 2 - A * Sz * U / 2 - 8 * U, Y, A * Sz * U + 16 * U, Sz * 1.4f * U, FLinearColor(0, 0, 0, .8f * C.A)); } FCanvasTextItem T(FVector2D(W / 2, Y), FText::FromString(X), FSlateFontInfo(F, FMath::Max(FMath::RoundToInt(Sz * U), 6), TEXT("Bold")), C); T.bCentreX = true; T.EnableShadow(FLinearColor(0, 0, 0, .8f * C.A)); Cv->DrawItem(T); };
	if (S.bHud && (S.bStreet || (bRace && R->Mode == 2)))
	{
		const FSADriftScore& D = Drift; if (D.Live > 60) { Txt(FString::Printf(TEXT("%.0f"), D.Live), H * .125f, 40, Wh); Txt(FString::Printf(TEXT("漂移 %.0f°   ×%.1f"), D.Angle, D.Mult), H * .125f + 56 * U, 17, Mg); }
		else if (Now - D.EndT < 1.6 && (D.bLost || D.Shown > 0)) Txt(D.bLost ? FString(TEXT("碰撞，这段漂移作废")) : FString::Printf(TEXT("+%.0f"), D.Shown), H * .135f, D.bLost ? 20 : 34, (D.bLost ? Am : Gd).CopyWithNewOpacity(FMath::Clamp(float(1.6 - (Now - D.EndT)) * 2, 0.f, 1.f)));
	}
	if (bRace) return; if (Now - MsgT < 4) { const float A = FMath::Clamp(float(4 - (Now - MsgT)) * 2, 0.f, 1.f); Txt(M1, H * .20f, 27, Mc.CopyWithNewOpacity(A)); if (!M2.IsEmpty()) Txt(M2, H * .20f + 42 * U, 17, Wh.CopyWithNewOpacity(A * .9f)); }
	if (Zone >= 0 && S.bHud) Txt(FString::Printf(TEXT("%s   %.0f / %.0f 分"), *L[Zone].Name, ZoneS + Drift.Live, L[Zone].Goal), 34 * U, 21, Mg);
	if (Chase == EChase::On)
	{
		float Nr = 1e9f; for (const auto& X : Cop) if (X.IsValid()) Nr = FMath::Min(Nr, float(FVector::Dist(X->GetActorLocation(), G->Car->GetActorLocation())) / 100); const bool bA = FMath::Fmod(Flash, .5f) < .25f; const float Bw = 360 * U, X0 = W / 2 - Bw / 2, Y = 72 * U; Txt(FString::Printf(TEXT("警车追逐   %d 辆   最近 %.0f m"), Cop.Num(), Nr), Y - 40 * U, 21, bA ? Rd : FLinearColor(.4f, .6f, 1)); Bx(X0, Y, Bw, 7 * U, FLinearColor(0, 0, 0, .55f));
		{ Bx(X0, Y, Bw * FMath::Clamp(Evade, 0.f, 1.f), 7 * U, Gd); Txt(Evade > .02f ? TEXT("正在甩开") : TEXT("拉开 95 米以上并保持住，否则会一直被撞"), Y + 12 * U, 15, Evade > .02f ? Gd : Gr); }
	}
}

// ---------------------------------------------------------------- 走查：-SAStreetTest（配 -SASave=目录 -SASet=文件）

void USAStreet::Test(float Dt)
{
	static const bool bOn = FCString::Stristr(FCommandLine::Get(), TEXT("-SAStreetTest")) != nullptr; if (!bOn) return; static const bool bPic = FCString::Stristr(FCommandLine::Get(), TEXT("-SAStreetTest=shots")) != nullptr; if (bPic) { Pics(Dt); return; } static int32 St = 0, I = -1, Sub = 0, Num = 0, Bad = 0, Ok = 0, Of = 0; static float T = 0, Mx = 0, Mn = 1e9f; static FSADriver Dr; static int32 Msgs = 0; ASAGameMode* G = Game(); ASACar* C = G->Car; USARace* R = USARace::Of(this); FSASave& Sv = FSASave::Get(); T += Dt; C->bAutoKeys = true;
	auto Ck = [&](const FString& N, bool b) { ++Num; Bad += !b; UE_LOG(LogTemp, Display, TEXT("SA_STREET_T %s %s"), b ? TEXT("通过") : TEXT("失败"), *N); }; auto Next = [&](int32 S) { St = S; I = -1; Sub = 0; T = 0; Ok = Of = 0; Mx = 0; Mn = 1e9f; C->KeySteer = C->KeyThrottle = C->KeyBrake = 0; }; auto Kill = [&] { if (Chase != EChase::None) EndChase(false); Heat = 0; };
	auto Put = [&](const FVector& P, const FVector& D, float V) { FTransform X; if (!C->Settle(P, FMath::RadiansToDegrees(FMath::Atan2(D.Y, D.X)), X)) return false; C->ResetTo(X); C->Chassis->Teleport(X, V * 100); C->bParked = false; Last = X.GetLocation(); return true; }; auto Run = [&](int32 Id, float Pc) { if (Dr.R != R->Data(Id)) Dr.Begin(R->Data(Id), R->Data(Id)->Nearest(C->GetActorLocation()), Pc, 0); Dr.Pace = Pc; Dr.Race(*C, Dt, {}); };
	if (static const bool bTr = FParse::Param(FCommandLine::Get(), TEXT("SATrace")); bTr && (St == 2 || St == 3) && I >= 0) { static float Lg = 0; Lg += Dt; if (Lg > (St == 2 ? .1f : 2.f)) { Lg = 0; const FRotator Q = C->GetActorRotation(); const FVector P = C->GetActorLocation(); UE_LOG(LogTemp, Display, TEXT("SA_SJ %s %.2f 位 %.0f %.0f %.0f 速 %.0f 竖 %.1f 倾 %.0f 俯 %.0f 向 %.0f 轮 %d 吸能 %.0f 油 %.2f 刹 %.2f 转 %.2f"), *L[I].Name, T, P.X, P.Y, P.Z, C->GetVelocity().Size() * .036f, C->GetVelocity().Z / 100, Q.Roll, Q.Pitch, Q.Yaw, C->WheelsOnGround(), C->Chassis->Absorbed / 1000, C->KeyThrottle, C->KeyBrake, C->KeySteer); } }
	switch (St)
	{
	case 0: if (T < 3) return; Ck(FString::Printf(TEXT("读到玩法点 %d 个，灯笼 %d 个"), L.Num(), NumItems()), L.Num() >= 58 && NumItems() == 40); Next(1); return;
	case 1: case 2:   // 测速点与飞跃点：在 40 米外以规定车速放手冲过去
	{
		static const bool bScan = FParse::Param(FCommandLine::Get(), TEXT("SAJumpScan")); static float JK = bScan ? 1.1f : 1.3f; Kill(); const FSAAct::EKind K = St == 1 ? FSAAct::Trap : FSAAct::Jump; if (I >= 0 && T < (St == 1 ? 1.6f : 4.f)) { if (WheelsUp < 0) WheelsUp = 0; if (C->WheelsOnGround() == 0) WheelsUp += Dt; return; } if (I >= 0) { const float V = Sv.Mark(Key(L[I])); const bool b = St == 1 ? FMath::Abs(V - L[I].Goal) < 14 : V > 3; Ok += b; ++Of; UE_LOG(LogTemp, Display, TEXT("SA_STREET_T   %s 记录 %.1f 目标 %.0f 离地 %.2f s 翻倒 %d"), *(L[I].Name + (St == 2 ? FString::Printf(TEXT(" 车速 %.0f"), L[I].B * JK) : FString())), V, L[I].Goal, WheelsUp, C->GetActorUpVector().Z < .5f); }
		if (St == 2 && bScan && I >= 0) { Sv.SetMark(Key(L[I]), 0); JK += .2f; if (JK < 1.75f) --I; else JK = 1.1f; } 
		WheelsUp = 0; for (++I; I < L.Num() && L[I].Kind != K; ++I) {} if (I >= L.Num()) { Ck(FString::Printf(TEXT("%s %d / %d 处有记录"), St == 1 ? TEXT("测速点") : TEXT("飞跃点"), Ok, Of), Ok == Of); Next(St + 1); return; } T = 0; const float V = (St == 1 ? L[I].Goal : float(L[I].B) * JK) / 3.6f; const float Bk = St == 1 ? 2500 : 3500; { const FSARoute* Rt = nullptr; int32 J = 0; double B = 1e18; for (const auto& Q : FSARouteInfo::All()) if (const FSARoute* X = R->Data(Q.Id)) { const int32 K0 = X->Nearest(L[I].P); if (const double E = FVector::DistSquared(X->Pos[K0], L[I].P) + ((X->Dir(K0) | L[I].D) < .7 ? 1e12 : 0); E < B) { B = E; Rt = X; J = K0; } } if (Rt && B < 1e6) { const int32 K1 = Rt->Ahead(J, Rt->Length - Bk); if (Put(Rt->Pos[K1], Rt->Dir(K1), V)) return; } } if (!Put(L[I].P - L[I].D * Bk, L[I].D, V)) Put(L[I].P - L[I].D * 1200, L[I].D, V); return;
	}
	case 3:   // 漂移区：沿路线开进去、开出来
	{
		static int32 Ch0 = 0, Re = 0;
		if (I >= 0 && Sub < 0)   // 与玩家重置同一条规则：落点周围 12 m 没有车才放，免得瞬移压在车流身上
		{
			const FVector P = L[I].P - L[I].D * 1500; FTransform X; if (T < 30 && C->Settle(P, FMath::RadiansToDegrees(FMath::Atan2(L[I].D.Y, L[I].D.X)), X) && !G->Vacant(X, 1200)) return;
			if (T > .5f) UE_LOG(LogTemp, Display, TEXT("SA_STREET_T   %s 等落点空出 %.1f s"), *L[I].Name, T); T = 0; Sub = 0; Ch0 = C->CarHits + C->WallHits; C->KeyBrake = 0; Put(P, L[I].D, 8); return;
		}
		Kill(); if (I >= 0) { const FSAAct& A = L[I]; Run(A.Route, .8f); if (Zone == I) Sub = 1; if (Sub == 1 && Zone < 0) { const bool b = !M1.Contains(TEXT("已离开")); Ok += b; ++Of; Sub = 2; UE_LOG(LogTemp, Display, TEXT("SA_STREET_T   %s 用时 %.1f s %s"), *A.Name, T, *M1); } if (Sub < 2 && T < 70) return; if (Sub < 2 && C->CarHits + C->WallHits > Ch0 && Re < 2) { ++Re; UE_LOG(LogTemp, Display, TEXT("SA_STREET_T   %s 撞上车流，重跑第 %d 次"), *A.Name, Re); --I; } else { if (Sub < 2) { ++Of; UE_LOG(LogTemp, Display, TEXT("SA_STREET_T   %s 没有完成 状态 %d"), *A.Name, Sub); } Re = 0; } }   // 测试驾驶员不看车流（公交大车记在 WallHits 里）；撞上了就换个时刻再来，照样要开得进、开得出
		for (++I; I < L.Num() && L[I].Kind != FSAAct::Drift; ++I) {} if (I >= L.Num()) { Ck(FString::Printf(TEXT("漂移区 %d / %d 能进能出"), Ok, Of), Ok == Of); Next(4); return; } T = 0; Sub = -1; Zone = -1; Dr.R = nullptr; C->KeySteer = C->KeyThrottle = 0; C->KeyBrake = 1; return;
	}
	case 4:   // 灯笼：每个位置车都放得下、碰得到
		Kill(); if (I >= 0 && T < .12f) return; for (++I; I < L.Num() && L[I].Kind != FSAAct::Item; ++I) {} T = 0; if (I < L.Num()) { if (!Put(L[I].P, FVector(1, 0, 0), 0)) UE_LOG(LogTemp, Display, TEXT("SA_STREET_T   %s 放不下车"), *L[I].Name); return; } Ck(FString::Printf(TEXT("灯笼收集 %d / %d"), GotItems(), NumItems()), GotItems() == NumItems()); Next(5); return;
	case 5:   // 漂移计分：手刹甩尾要有分；带着分撞一下要作废
		if (I < 0) { I = 0; const FSARoute* Q = nullptr; int32 B = 0; float Bw = 0; for (const auto& Y : FSARouteInfo::All()) if (const FSARoute* X = R->Data(Y.Id)) for (int32 J = 0; J < X->Num(); J += 5) if (float W = X->Width[J] - 1500 * FMath::Abs(1 - float(X->Dir(J) | X->Dir(X->Ahead(J, 4000)))); W > Bw) { Bw = W; Q = X; B = J; } Put(Q->Pos[B], Q->Dir(B), 17); Drift.Reset(); Drift.Hits = C->WallHits + C->CarHits; return; } if (Sub == 0) { C->KeySteer = T > .3f && T < .9f ? .8f : 0; C->bKeyHand = T > .45f && T < 1.4f; static float Mb = 0; Mb = FMath::Max(Mb, float(FMath::Abs(C->Sim().beta)) * 57.3f); C->KeyThrottle = 0; Mx = FMath::Max(Mx, Drift.Live); if (T > 2.4f) { Ck(FString::Printf(TEXT("手刹甩尾得分 %.0f，侧偏 %.0f°，撞 %d"), Mx, Mb, C->WallHits), Mx > 15); FSADriftScore D; D.Hits = C->WallHits + C->CarHits - 1; D.Live = 500; D.Tick(*C, Dt); Ck(TEXT("撞到东西时这一段作废"), D.Live == 0 && D.bLost && D.Total == 0); C->bKeyHand = false; Next(6); } } return;
	case 6:   // 警车：出动、追上、停车后反复冲撞；血条：玩家 5 倍；警车撞毁后重新出车；玩家清零后追逐结束，在最近停车场换成那里的车
	{
		static int32 H0 = 0, R0 = 0, Pt = 0; static FVector Pd; USAChassis& K = *C->Chassis;
		if (I < 0) { I = 0; Kill(); const FSARoute* Q = R->Data(1); Dr.R = nullptr; Tr.Reset(); Put(Q->Pos[10], Q->Dir(10), 10); return; } if (T < 25) { Run(1, .7f); return; } if (Sub == 0) { Sub = 1; Call(1, TEXT("走查")); } if (Sub == 1) { Run(1, .7f); if (Chase == EChase::On) { Sub = 2; Mx = T; } else if (T > 80) { Ck(TEXT("警车出动超时"), false); Next(8); } return; }
		for (auto& X : Cop) if (X.IsValid()) Mn = FMath::Min(Mn, float(FVector::Dist(X->GetActorLocation(), C->GetActorLocation())) / 100);
		if (Sub == 2) { Run(1, .7f); if (T > Mx + 45) { Ck(FString::Printf(TEXT("45 秒内警车最近追到 %.0f m"), Mn), Mn < 30); const ASACar* X = Cop.Num() ? Cop[0].Get() : nullptr; Ck(TEXT("玩家血量上限是警车的 5 倍"), X && FMath::IsNearlyEqual(K.HpMax(), 5 * X->Chassis->HpMax())); Sub = 3; Mx = T; H0 = C->CarHits; K.Heal(); } return; }
		if (Sub == 3) { C->KeyThrottle = C->KeySteer = 0; C->KeyBrake = C->Kmh() > 1; if (T > Mx + 45) { Ck(FString::Printf(TEXT("停车 45 秒被撞 %d 次，血量剩 %.0f%%，追逐仍在继续"), C->CarHits - H0, K.HpF() * 100), C->CarHits - H0 >= 3 && K.HpF() < .97f && Chase == EChase::On); if (Cop.Num() && Cop[0].IsValid()) { auto& X = *Cop[0]->Chassis; X.Hp = 0; X.DeadAt = GetWorld()->GetTimeSeconds(); } Sub = 4; Mx = T; Dr.R = nullptr; } return; }
		if (Sub == 4) { Run(1, .7f); const bool bBack = Cop.Num() && Cop[0].IsValid() && Cop[0]->Chassis->Hp > 0; if (!bBack && T < Mx + 40) return; Ck(FString::Printf(TEXT("警车撞毁后 %.1f 秒重新出车"), T - Mx), bBack); Sub = 5; Pt = 0; Mx = T; Pd = C->GetActorLocation(); R0 = G->ResetCount(); K.Hp = 0; K.DeadAt = GetWorld()->GetTimeSeconds(); return; }
		// 从 6 个相隔很远的地方各毁一次：每次都要落在离损毁处最近的停车点、开那里的车
		if (Sub == 5)
		{
			if (G->ResetCount() == R0 && T < Mx + 5) return; const auto& Ls = GetWorld()->GetSubsystem<USASpots>()->List(); int32 B = 0, At = 0; for (int32 J = 0; J < Ls.Num(); ++J) { if (FVector::DistSquared(Ls[J].P, Pd) < FVector::DistSquared(Ls[B].P, Pd)) B = J; if (FVector::DistSquared(Ls[J].P, C->GetActorLocation()) < FVector::DistSquared(Ls[At].P, C->GetActorLocation())) At = J; }
			if (T < Mx + 4) return; const bool b = At == B && FVector::Dist(Ls[At].P, C->GetActorLocation()) < 60 && K.CarId == Ls[At].Car && K.HpF() > .99f && FMath::IsNearlyEqual(K.HpMax(), USAChassis::BaseHp * 5) && !C->bWreck && Chase == EChase::None && !Cop.Num() && C->WheelsOnGround() == 4 && C->GetVelocity().Size() < 10;
			Ck(FString::Printf(TEXT("损毁后在 %s 重生，开 %s，距损毁处 %.0f m（最近的是 %s），血量 %.0f%%，警车 %d，四轮 %d"), *Ls[At].Name, *K.CarId, FVector::Dist(Pd, C->GetActorLocation()) / 100, *Ls[B].Name, K.HpF() * 100, Cop.Num(), C->WheelsOnGround()), b);
			if (++Pt < 6) { const FSARoute* Q = R->Data(1); const int32 J = Q->Num() * Pt / 6; Put(Q->Pos[J], Q->Dir(J), 0); Pd = C->GetActorLocation(); R0 = G->ResetCount(); K.Hp = 0; K.DeadAt = GetWorld()->GetTimeSeconds(); Mx = T; return; }
			const FSARoute* Q = R->Data(1); Put(Q->Pos[10], Q->Dir(10), 10); Dr.R = nullptr; Next(7); return;
		}
		return;
	}
	case 7:   // 甩开：把警车留在 300 米后面
		if (I < 0) { I = 0; CoolT = 0; C->KeyBrake = 0; Dr.R = nullptr; } Run(1, .95f); if (Sub == 0 && T > 12) { Sub = 1; Call(1, TEXT("走查")); } if (Sub == 1 && Chase == EChase::On && Cop.Num()) { if (Mx == 0) Mx = T; for (auto& X : Cop) if (X.IsValid()) { X->Freeze(true); } Sub = 2; } if (Sub == 2 && (Chase == EChase::Away || Chase == EChase::None || T > Mx + 60)) { Ck(FString::Printf(TEXT("拉开后 %.0f 秒甩掉，累计 %.0f 次"), T - Mx, Sv.Mark(TEXT("escape"))), Sv.Mark(TEXT("escape")) >= 1); Next(8); } if (Sub < 2 && T > 90) { Ck(TEXT("第二次出动超时"), false); Next(8); } return;
	case 8: { Kill(); FSASettings& S = FSASettings::Get(); S.bPolice = false; Call(1, TEXT("走查")); Ck(TEXT("关掉警车后不出动"), Chase == EChase::None); S.bPolice = true; Sv.Save(); FSASave A; A.Load(); int32 N = 0; for (const FSAAct& X : L) N += FMath::IsNearlyEqual(A.Mark(Key(X)), Sv.Mark(Key(X)), .01f); Ck(FString::Printf(TEXT("记录写盘再读回 %d / %d 一致"), N, L.Num()), N == L.Num() && !FSASave::Off()); UE_LOG(LogTemp, Display, TEXT("SA_STREET_T 结束 共 %d 项 失败 %d"), Num, Bad); FPlatformMisc::RequestExit(false); St = 9; return; }
	default: return;
	}
}

/** -SAStreetTest=shots：标识、警车、对手车、赛事页、地图的实景截图，存 Saved/Shots/st_*.png */
void USAStreet::Pics(float Dt)
{
	static int32 St = 0; static float T = 0; static bool b0 = true; static FSADriver Dr; static FString Tag; ASAGameMode* G = Game(); ASACar* C = G->Car; USARace* R = USARace::Of(this); if (G->WarmAt >= 0) return; T += FMath::Min(Dt, .1f); C->bAutoKeys = true; if (Tag.IsEmpty()) { Tag = TEXT("a"); FParse::Value(FCommandLine::Get(), TEXT("SATag="), Tag); }
	auto Snap = [&](const TCHAR* N) { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/st_%s_%s.png"), *Tag, N), true, false); UE_LOG(LogTemp, Display, TEXT("SA_STREET_T 截图 %s"), N); }; auto Next = [&] { ++St; T = 0; b0 = true; C->KeySteer = C->KeyThrottle = C->KeyBrake = 0; }; const bool bIn = b0; b0 = false; static bool bSh = false; if (bIn) bSh = false; auto Once = [&](float At, const TCHAR* N) { if (!bSh && T > At) { bSh = true; Snap(N); } return bSh && T > At + .5f; };
	auto Near = [&](FSAAct::EKind K, int32 Nth, float Bk) { for (const FSAAct& A : L) if (A.Kind == K && Nth-- == 0) { FTransform X; for (const FVector& O : { A.P - A.D * Bk, A.P + A.R * Bk, A.P + A.D * Bk, A.P - A.R * Bk }) if (const FVector F = (A.P - O).GetSafeNormal2D(); C->Settle(O, FMath::RadiansToDegrees(FMath::Atan2(F.Y, F.X)), X)) { C->ResetTo(X); break; } } }; auto Run = [&](float Pc) { if (!Dr.R) Dr.Begin(R->Data(1), R->Data(1)->Nearest(C->GetActorLocation()), Pc, 0); Dr.Race(*C, Dt, {}); };
	if (T < .1f && St < 1) return; switch (St)
	{
	case 0: if (bIn || T < 6) return; Next(); return;
	case 1: if (bIn) Near(FSAAct::Trap, 1, 1400); if (Once(4, TEXT("1测速"))) Next(); return; case 2: if (bIn) Near(FSAAct::Drift, 0, 1400); if (Once(4, TEXT("2漂移区"))) Next(); return; case 3: if (bIn) Near(FSAAct::Jump, 0, 1400); if (Once(4, TEXT("3飞跃"))) Next(); return; case 4: if (bIn) Near(FSAAct::Item, 5, 900); if (Once(4, TEXT("4灯笼"))) Next(); return;
	case 5: if (bIn) { const FSARoute* Q = R->Data(1); FTransform X; C->Settle(Q->Pos[10], Q->Dir(10).Rotation().Yaw, X); C->ResetTo(X); Dr.R = nullptr; Tr.Reset(); } static int32 Pc = 0; static float Pq = 0; if (Pc >= 3 && Pc < 6) { Pq += Dt; if (Pc == 3 && Pq > .7f) { Pc = 4; Snap(TEXT("9损毁")); } else if (Pc == 4 && Pq > 3.2f) { Pc = 5; Snap(TEXT("10停车场重生")); } else if (Pc == 5 && Pq > 4.5f) { Pc = 6; Dr.R = nullptr; Tr.Reset(); CoolT = 0; T = 0; } return; } if (T < 20 || Chase != EChase::On) { Run(.7f); if (T > 20 && Chase == EChase::None) Call(1, TEXT("走查")); if (T > 70) Next(); return; } if (Pc < 3 && Cop.Num() && Cop[0].IsValid()) { Pq += Dt; C->KeyThrottle = C->KeySteer = 0; C->KeyBrake = C->Kmh() > 1; const float Dc = float(FVector::Dist(Cop[0]->GetActorLocation(), C->GetActorLocation())); if (Pc == 0 && Dc < 1600 && C->Kmh() < 5) { Pc = 1; Pq = 0; } else if (Pc == 1 && Pq > 7) { Pc = 2; Pq = 0; Snap(TEXT("8冲撞")); } else if (Pc == 2 && Pq > 1) { Pc = 3; Pq = 0; C->Chassis->Hp = 0; } return; }   // 停车挨撞、血量清零各一张
		Run(.55f); if (Cop.Num() && Cop[0].IsValid() && !bSh)   // 冻住警车，把玩家车放到它后面两侧各拍一张
			{ ASACar* X = Cop[0].Get(); static bool bP = false; static float Pt = 0; if (!bP) { if (ChaseT < 6) return; bP = true; X->Freeze(true); FTransform Q; if (C->Settle(X->GetActorLocation() - X->GetActorForwardVector() * 900 + X->GetActorRightVector() * 120, X->GetActorRotation().Yaw, Q)) C->ResetTo(Q); Pt = 0; } X->SetActorHiddenInGame(false); C->KeyThrottle = 0; Pt += Dt; if (Pt > 1.5f) { bSh = true; Snap(TEXT("5警车")); T = 200; } } if (T > 201) { EndChase(false); Next(); } return;
	case 6: if (bIn) R->BeginAs(1, 3); if (R->Phase() == USARace::EPhase::Run) { if (!Dr.R || Dr.R != R->Data(3)) Dr.Begin(R->Data(3), 0, .75f, 0); Dr.Race(*C, Dt, {}); } if (!bSh && R->Phase() == USARace::EPhase::Run && R->Time() > .1) { bSh = true; Snap(TEXT("6发车")); T = 0; } if (bSh && T > 6 && T < 50) { Snap(TEXT("7对手赛")); T = 100; } if (T > 101 && bSh) { R->Leave(); Next(); } return;
	default: break;
	}
	if (St == 7) { UE_LOG(LogTemp, Display, TEXT("SA_STREET_T 截图完成")); FPlatformMisc::RequestExit(false); St = 99; }
}
