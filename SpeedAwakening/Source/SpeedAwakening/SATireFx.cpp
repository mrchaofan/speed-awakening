#include "SATireFx.h"
#include "SACar.h"
#include "SACity.h"
#include "SAChassis.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "EngineUtils.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "RHI.h"
#include "UnrealClient.h"

namespace
{
	FVector U3(const sa::V3& V, double K = 100) { return FVector(V.x, V.y, V.z) * K; }
	constexpr float Reach = 15000.f, SegLife = 90.f;   // 150 m 外不生成、已有的回收；胎印保留 90 s
	constexpr float GripPaved = .85f;                  // 附着系数低于此值为草地、泥地、河滩：不出胎烟和胎印
	const TCHAR* WN[4] = { TEXT("左前"), TEXT("右前"), TEXT("左后"), TEXT("右后") };
}

ASATireFx::ASATireFx()
{
	PrimaryActorTick.bCanEverTick = true; PrimaryActorTick.TickGroup = TG_PostPhysics; RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	auto Mk = [&](const TCHAR* N) { auto* C = CreateDefaultSubobject<UInstancedStaticMeshComponent>(N); C->SetupAttachment(RootComponent); C->SetMobility(EComponentMobility::Movable); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetGenerateOverlapEvents(false); C->SetCanEverAffectNavigation(false); C->SetCastShadow(false); C->bAffectDynamicIndirectLighting = C->bAffectDistanceFieldLighting = false; C->bReceivesDecals = false; return C; };
	Smoke = Mk(TEXT("Smoke")); Tread = Mk(TEXT("Tread")); Smoke->SetTranslucentSortPriority(2);
}

void ASATireFx::BeginPlay()
{
	Super::BeginPlay(); bTest = FParse::Param(FCommandLine::Get(), TEXT("SAFxTest"));
	UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/FX/SM_FxQuad.SM_FxQuad")); auto* A = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/FX/M_FxSmoke.M_FxSmoke")); auto* B = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/FX/M_FxTread.M_FxTread"));
	if (!M || !A || !B) UE_LOG(LogTemp, Error, TEXT("SA_FX 资产缺失，先运行 ue.sh fx"));
	auto Fill = [&](UInstancedStaticMeshComponent* C, UMaterialInterface* X, int32 N, int32 D) { C->SetStaticMesh(M); C->SetMaterial(0, X); C->SetNumCustomDataFloats(D); TArray<FTransform> Tr; Tr.Init(FTransform(FQuat::Identity, FVector::ZeroVector, FVector(.001f)), N); C->AddInstances(Tr, false, true); };   // 一次占满，运行中只改写
	Fill(Smoke, A, MaxPuff, NP); Fill(Tread, B, MaxSeg, NS); PuffDie.Init(-1, MaxPuff); SegDie.Init(-1, MaxSeg); SegP.Init(FVector::ZeroVector, MaxSeg); Cars.SetNum(MaxCar); Npc.SetNum(MaxNpc);
	if (FParse::Param(FCommandLine::Get(), TEXT("SAFxOff"))) SetEnabled(false);
}

int32 ASATireFx::PuffUsed() const { int32 N = 0; for (double X : PuffDie) N += X > Now; return N; }
int32 ASATireFx::SegUsed() const { int32 N = 0; for (double X : SegDie) N += X > Now; return N; }
void ASATireFx::SetEnabled(bool b) { bOn = b; Smoke->SetVisibility(b); Tread->SetVisibility(b); if (!b) for (auto* L : { &Cars, &Npc }) for (FCarFx& C : *L) C = FCarFx(); }
/** 实例缩放与材质里抵消用的缩放必须一起改，否则面片会反向撑大 */
void ASATireFx::Kill(int32 K) { SegDie[K] = -1; Tread->UpdateInstanceTransform(K, FTransform(FQuat::Identity, SegP[K], FVector(.001f)), true, false, true); Tread->SetCustomDataValue(K, 16, 0, false); Tread->SetCustomDataValue(K, 17, .001f, false); }
void ASATireFx::ClearAll()
{
	for (int32 K = 0; K < MaxSeg; ++K) if (SegDie[K] > 0) Kill(K); for (int32 K = 0; K < MaxPuff; ++K) if (PuffDie[K] > 0) { PuffDie[K] = -1; Smoke->UpdateInstanceTransform(K, FTransform(FQuat::Identity, Eye, FVector(.001f)), true, false, true); Smoke->SetCustomDataValue(K, 4, 0, false); Smoke->SetCustomDataValue(K, 3, -1e6f, false); Smoke->SetCustomDataValue(K, 14, .001f, false); }
	for (auto* L : { &Cars, &Npc }) for (FCarFx& C : *L) C = FCarFx();
}

/** 找到或占用一个车位；满了就让出最久没用的 */
ASATireFx::FCarFx* ASATireFx::Slot(TArray<FCarFx>& L, USAChassis* C, int32 Id)
{
	FCarFx* O = &L[0]; for (FCarFx& X : L) { if (C ? X.C.Get() == C : X.Npc == Id) return &X; if (X.Seen < O->Seen) O = &X; } *O = FCarFx(); O->C = C; O->Npc = Id; return O;
}

void ASATireFx::Tick(float Dt)
{
	Super::Tick(Dt); Now = GetWorld()->GetTimeSeconds(); if (Dt <= 0) return; if (bTest && (FApp::CanEverRender() ? Shots(Dt) : Test(Dt))) return; if (!bOn) return; const double T0 = FPlatformTime::Seconds();
	const ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); ASACar* P = G ? G->Car.Get() : nullptr; if (!P) return; Eye = P->GetActorLocation();
	if (P->bGarage || P->bFrozen) { for (FCarFx& X : Cars) X = FCarFx(); } else Car(P->Chassis, true, Dt);
	for (TActorIterator<ASATraffic> I(GetWorld()); I; ++I) if (I->bActive && FVector::DistSquared(I->GetActorLocation(), Eye) < Reach * Reach) Car(I->Chassis, false, Dt);
	Npcs(Dt); for (auto* L : { &Cars, &Npc }) for (FCarFx& X : *L) if (X.Seen >= 0 && X.Seen < Now - .5) X = FCarFx();
	Reap(); CostMs = (FPlatformTime::Seconds() - T0) * 1000;
}

/** 有完整动力学的车：逐轮取本帧的滑动摩擦功 */
void ASATireFx::Car(USAChassis* C, bool bPlayer, float Dt)
{
	const sa::Vehicle& M = C->Sim; if (M.s.gears.empty()) return; FCarFx& X = *Slot(Cars, C, -1); const bool bNew = X.Seen < 0; X.Seen = Now; const FTransform& F = C->GetComponentTransform(); const FVector Fx = F.GetUnitAxis(EAxis::X), Rt = F.GetUnitAxis(EAxis::Y), V = C->GetPhysicsLinearVelocity(), Om = C->GetPhysicsAngularVelocityInRadians(), Cm = C->GetCenterOfMass();
	for (int32 I = 0; I < 4; ++I)
	{
		const sa::Wheel& W = M.w[I]; FWheelFx& Y = X.W[I]; FWheelIn In; const double H = W.heat; const bool bReset = bNew || H < Y.Heat; const double E = bReset ? 0 : H - Y.Heat; Y.Heat = H; if (bReset) { Y.S.bOn = Y.bP = false; Y.Pw = 0; }   // 功清零＝车被重置
		In.bOk = W.contact && W.fz > 150 && W.mu >= GripPaved && W.normal.z > .7; In.P = U3(W.point); In.N = U3(W.normal, 1); In.Fwd = Fx * FMath::Cos(W.steer) + Rt * FMath::Sin(W.steer); In.V = V + (Om ^ (In.P - Cm)); In.Spin = In.Fwd * -W.slipX * 100; In.Half = M.s.ax[I / 2].w * 50; In.Patch = M.s.ax[I / 2].r * 24; In.Power = E / Dt * FMath::SmoothStep(.8f, 1.3f, float(W.slip));   // 过了附着峰值才算真正滑动
		
		if (bPlayer) PowerKw[I] = In.Power / 1000; Wheel(Y, In, Dt, bPlayer ? I : -1);
	}
}

/** 普通车流没有轮胎模型，只有滑移源：两个后轮接地点、车速与 0~1 滑移强度 */
void ASATireFx::Npcs(float Dt)
{
#if SA_NPC_SLIP
	const TActorIterator<ASACity> C(GetWorld()); if (!C) return; static TArray<FSlip> Src; Src.Reset(); C->SlipSources(Eye, Reach, Src); Src.Sort([&](const FSlip& A, const FSlip& B) { return FVector::DistSquared(A.P[0], Eye) < FVector::DistSquared(B.P[0], Eye); });
	for (int32 K = 0; K < FMath::Min(Src.Num(), MaxNpc / 2); ++K)   // 近的优先
	{
		const FSlip& S = Src[K]; FCarFx& X = *Slot(Npc, nullptr, S.Id); X.Seen = Now;
		for (int32 I = 0; I < 2; ++I)
		{
			FWheelIn In; FHitResult H; if (GetWorld()->LineTraceSingleByChannel(H, S.P[I] + FVector(0, 0, 60), S.P[I] - FVector(0, 0, 60), ECC_Visibility)) { const auto* Sm = Cast<UStaticMeshComponent>(H.GetComponent()); In.bOk = H.ImpactNormal.Z > .7f && !(Sm && Sm->GetStaticMesh() && SASurfName(Sm->GetStaticMesh()->GetName()).StartsWith(TEXT("W_terrain"))); In.P = H.ImpactPoint; In.N = H.ImpactNormal; }
			const FVector Ax = (S.P[1] - S.P[0]).GetSafeNormal(); In.Fwd = Ax ^ FVector::UpVector; In.V = S.V; In.Power = FMath::Clamp(S.Slip, 0.f, 1.f) * 3300 * FMath::Max(S.V.Size() * .01f, 4.f); Wheel(X.W[I], In, Dt, -1);
		}
	}
#endif
}

void ASATireFx::Wheel(FWheelFx& X, const FWheelIn& W, float Dt, int32 Tag)
{
	const float Sp = FVector::VectorPlaneProject(W.V, W.N).Size() * .01f; if (X.bP && FVector::Dist(X.P, W.P) > Sp * Dt * 250 + 150) { X.S.bOn = X.bP = false; X.Pw = 0; }   // 瞬移：断开
	const float Pw = W.bOk ? W.Power : 0; X.Pw += (Pw - X.Pw) * FMath::Min(1.f, Dt / (Pw > X.Pw ? .04f : .20f));
	// 胎印看单位行程上磨掉多少（等于滑动摩擦力在行程上的占比），烟看功率
	const float PerM = W.bOk ? Pw / FMath::Max(Sp, .6f) : 0, Ink = Pw > 700 ? FMath::SmoothStep(450.f, 2600.f, PerM * .10f / FMath::Max(W.Half * .01f, .06f)) : 0; Strip(X.S, W.P, W, Ink, Tag);
	const float I = W.bOk ? FMath::SmoothStep(3e3f, 55e3f, X.Pw) : 0; const FVector P0 = X.bP ? X.P : W.P; X.P = W.P; X.bP = W.bOk; if (I < .015f) { X.Acc = .9f; return; }
	const float D = FVector::Dist(W.P, Eye), Lod = FMath::GetMappedRangeValueClamped(FVector2D(5000, 15000), FVector2D(1, .3f), D); X.Acc += Dt * FMath::Lerp(9.f, 24.f, I) * (1 + Sp * .035f) * Lod; const int32 N = FMath::Min(int32(X.Acc), 4); X.Acc -= int32(X.Acc);
	for (int32 K = 0; K < N; ++K) Puff(FMath::Lerp(P0, W.P, (K + Rnd.FRand()) / N), W, I, Tag);
}

void ASATireFx::Puff(const FVector& P, const FWheelIn& W, float I, int32 Tag)
{
	const int32 K = PuffAt; if (PuffDie[K] > Now) { ++PuffDrop; return; } PuffAt = (PuffAt + 1) % MaxPuff; auto R = [&] { return Rnd.FRandRange(-1.f, 1.f); };
	const FVector Sd = W.N ^ W.Fwd; FVector V = W.V * .30f + W.Spin.GetClampedToMaxSize(1500) * .22f + Sd * (R() * 95) + W.Fwd * (R() * 60) + FVector(0, 0, 25 + 45 * Rnd.FRand()); const float Li = FMath::Lerp(1.3f, 2.9f, I) * Rnd.FRandRange(.8f, 1.2f), R0 = 16 + 10 * Rnd.FRand(), R1 = FMath::Lerp(75.f, 185.f, I) * Rnd.FRandRange(.75f, 1.25f), Dr = 2.1f, Rs = 22 + 26 * Rnd.FRand();
	const float Sc = (V.Size() / Dr + (85 + Rs) * Li + R1 * 1.6f) / 50; const FVector Off = W.Spin.GetSafeNormal() * 12 + Sd * (R() * W.Half);
	const float D[NP] = { float(V.X), float(V.Y), float(V.Z), float(Now), Li, R0, R1, FMath::Lerp(.10f, .62f, I), Rnd.FRand(), float(Off.X), float(Off.Y), float(Off.Z), Dr, Rs, Sc };
	PuffDie[K] = Now + Li; Smoke->UpdateInstanceTransform(K, FTransform(FQuat::Identity, P, FVector(Sc)), true, false, true); Smoke->SetCustomData(K, MakeArrayView(D, NP), false); if (Tag >= 0) ++Puffs[Tag];
}

/** 延伸胎印：同向时拉长当前段，转弯、浓度变化或够长时落定并从同一条边继续，段间无缝无重叠 */
void ASATireFx::Strip(FStrip& S, const FVector& P, const FWheelIn& W, float I, int32 Tag)
{
	if (S.bOn && S.Slot >= 0 && (I < .03f || FVector::Dist(S.Last, P) > 600)) { PutSeg(S, S.Last, S.T, 0, Tag); S.bOn = false; return; } if (I < .03f) { S.bOn = false; return; }
	auto Begin = [&] { S = FStrip(); S.bOn = S.bFirst = true; S.A = S.Last = P; S.U = Rnd.FRand() * 2; }; if (!S.bOn) { Begin(); return; }
	const FVector D = P - S.A; const float L = D.Size(); if (L < 4) return; if (FMath::Abs(D | W.N) > L * .3f) { Begin(); return; }   // 上下路缘：断开
	const FVector X = D / L; const float C = FMath::Min(1.f, FMath::Abs(float(X | W.Fwd))); const FVector R = (W.N ^ X).GetSafeNormal() * (W.Half * C + W.Patch * FMath::Sqrt(1 - C * C)); if (!S.bR) { S.R = R; S.bR = true; }
	const FVector Old = S.T; const bool bNew = S.Slot < 0; S.T = R; PutSeg(S, P, R, I, Tag); S.Last = P;
	if (L > (S.bFirst ? 30 : 95) || (L > 15 && (FMath::Abs(I - S.IA) > .18f || (S.R.GetSafeNormal() | R.GetSafeNormal()) < .9986f)) || (!bNew && (Old.GetSafeNormal() | R.GetSafeNormal()) < .9986f))
	{
		if (bTest) { FHitResult H; for (float F : { -.9f, 0.f, .9f }) { const FVector Q = (S.A + P) * .5f + (S.R + R) * .5f * F; if (GetWorld()->LineTraceSingleByChannel(H, Q + W.N * 40, Q - W.N * 40, ECC_Visibility, FCollisionQueryParams(NAME_None, false, GetWorld()->GetAuthGameMode<ASAGameMode>()->Car))) { const double Gp = FMath::Abs((H.ImpactPoint - Q) | W.N); GapSum += Gp; GapMax = FMath::Max(GapMax, Gp); ++GapN; } } Cross += L > 600; }
		S.A = P; S.R = R; S.IA = I; S.U = FMath::Fmod(S.U + L * .01f, 200.f); S.Slot = -1; S.bFirst = false;
	}
}

void ASATireFx::PutSeg(FStrip& S, const FVector& B, const FVector& RB, float IB, int32 Tag)
{
	if (S.Slot < 0)
	{
		S.Slot = SegAt; SegAt = (SegAt + 1) % MaxSeg; if (Tag >= 0) ++Segs[Tag];
		const int32 K = (SegAt + SegSpare) % MaxSeg; if (SegDie[K] > Now + 3) { SegDie[K] = Now + 3; Tread->SetCustomDataValue(K, 16, float(Now + 3), false); }   // 快被环形池覆盖的旧段提前 3 s 淡出
	}
	const FVector O = (S.A + B) * .5f, a = S.A - O, b = B - O; const float L = (B - S.A).Size(), Sc = (L + 2 * FMath::Max(S.R.Size(), RB.Size()) + 12) / 100;
	const float D[NS] = { float(a.X), float(a.Y), float(a.Z), float(b.X), float(b.Y), float(b.Z), float(S.R.X), float(S.R.Y), float(S.R.Z), float(RB.X), float(RB.Y), float(RB.Z), S.IA, IB, S.U, L * .01f, float(Now + SegLife), Sc, FMath::Clamp(1.15f - IB, .15f, .9f) };
	SegDie[S.Slot] = Now + SegLife; SegP[S.Slot] = O; Tread->UpdateInstanceTransform(S.Slot, FTransform(FQuat::Identity, O, FVector(Sc)), true, false, true); Tread->SetCustomData(S.Slot, MakeArrayView(D, NS), false);
}

/** 每帧查一小段：过期或离玩家 150 m 以上的收回（材质已先行淡出） */
void ASATireFx::Reap() { for (int32 I = 0; I < 96; ++I) { ReapAt = (ReapAt + 1) % MaxSeg; if (SegDie[ReapAt] > 0 && (SegDie[ReapAt] < Now || FVector::DistSquared(SegP[ReapAt], Eye) > Reach * Reach)) Kill(ReapAt); } }

/** 无渲染验收：60000 高处的平台上，前驱、后驱、四驱各做起步、制动、手刹、漂移；再连续漂移 60 s、重置不连线、出 150 m 回收 */
bool ASATireFx::Test(float Dt)
{
	ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); ASACar* C = G ? G->Car.Get() : nullptr; if (!C || !G->bPlaced) return true; static const TCHAR* Ids[] = { TEXT("golf2"), TEXT("p406"), TEXT("e46gtr"), TEXT("evo9"), TEXT("r34"), TEXT("r35"), TEXT("v60") }; static const TCHAR* Nm[] = { TEXT("起步"), TEXT("制动"), TEXT("手刹"), TEXT("漂移") }; static float Vm = 0, Next = 0; static double M0 = 0, Km[4]; static int32 Mx = 0, Mp = 0, S0 = 0; static uint64 Fr = 0;
	const FVector C0(0, 0, 60000); const FTransform Go(FRotator::ZeroRotator, C0); auto Pick = [&](const TCHAR* Id) { const auto& A = FSACarSpec::All(); for (int32 I = 0; I < A.Num(); ++I) if (A[I].Id == Id) C->SetModel(I); C->Sim().abs = C->Sim().tcs = false; C->Sim().mode = sa::Mode::Off; };
	auto Zero = [&] { for (int32 I = 0; I < 4; ++I) { Puffs[I] = Segs[I] = 0; Km[I] = PowerKw[I] = 0; } Vm = 0; C->KeySteer = C->KeyThrottle = C->KeyBrake = 0; C->bKeyHand = false; T = 0; };
	if (St == -1)
	{
		FActorSpawnParameters Pm; Pm.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; auto* A = GetWorld()->SpawnActor<AStaticMeshActor>(C0 - FVector(0, 0, 500), FRotator::ZeroRotator, Pm); A->SetMobility(EComponentMobility::Movable); A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); A->SetActorScale3D(FVector(4000, 4000, 10)); A->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll"));
		C->bAutoKeys = true; St = 0; if (FParse::Param(FCommandLine::Get(), TEXT("SAFxGrass"))) St = UE_ARRAY_COUNT(Ids) * 4 + 3; T = -1; return true;
	}
	T += Dt; const int32 NC = UE_ARRAY_COUNT(Ids); for (int32 I = 0; I < 4; ++I) Km[I] = FMath::Max(Km[I], double(PowerKw[I])); Vm = FMath::Max(Vm, C->Kmh());
	auto Tele = [&](float Kmh) { C->ResetTo(Go); C->Chassis->Cmd.bHand = false; C->bParked = false; if (Kmh > 0) C->Chassis->Teleport(Go, Kmh / .036f); };
	if (St < NC * 4)
	{
		const int32 K = St % 4; if (T < 0) return true; if (Cs == 0) { if (K == 0) Pick(Ids[St / 4]); ClearAll(); Zero(); Tele(K == 0 ? 0 : K == 1 ? 100 : K == 2 ? 75 : 60); Cs = 1; return true; }
		if (K == 0) C->KeyThrottle = T > .6f; if (K == 1) C->KeyBrake = 1; if (K == 2) C->bKeyHand = true; if (K == 3) { C->KeySteer = T < 1.2f ? 1 : 0; C->bKeyHand = T > .35f && T < .9f; C->KeyThrottle = T > .9f; }
		if (T > (K == 0 ? 3.6f : 4.f))
		{
			UE_LOG(LogTemp, Display, TEXT("SA_FX %s 驱动%d %s | 烟团 %s%d %s%d %s%d %s%d | 胎印段 %d %d %d %d | 峰值功率kW %.0f %.0f %.0f %.0f | 最高 %.0f km/h"), *C->Chassis->CarId, int32(C->Sim().s.drive), Nm[K], WN[0], Puffs[0], WN[1], Puffs[1], WN[2], Puffs[2], WN[3], Puffs[3], Segs[0], Segs[1], Segs[2], Segs[3], Km[0], Km[1], Km[2], Km[3], Vm);
			++St; Cs = 0; T = 0;
		}
		return false;
	}
	if (St == NC * 4)   // 连续漂移 60 s：满舵全油原地画圆
	{
		if (Cs == 0) { Pick(TEXT("e46gtr")); ClearAll(); Zero(); Tele(30); Cs = 1; Next = 5; Mx = Mp = 0; Fr = GFrameCounter; return true; } C->KeySteer = 1; C->KeyThrottle = 1; Mp = FMath::Max(Mp, PuffUsed()); Mx = FMath::Max(Mx, SegUsed()); static double Cost = 0; if (T < .1f) Cost = 0; Cost += CostMs;
		if (T > Next) { const double Mb = FPlatformMemory::GetStats().UsedPhysical / 1048576.0; if (Next < 6) M0 = Mb; UE_LOG(LogTemp, Display, TEXT("SA_FX 连续漂移 %.0f s 烟 %d/%d（丢弃 %d） 胎印 %d/%d 进程 %.1f MB（相对 5 s %+.1f） 车速 %.0f 本类 CPU 均 %.3f ms"), T, PuffUsed(), MaxPuff, PuffDrop, SegUsed(), MaxSeg, Mb, Mb - M0, C->Kmh(), Cost / FMath::Max<uint64>(GFrameCounter - Fr, 1)); Next += 5; }
		if (T > 61) { UE_LOG(LogTemp, Display, TEXT("SA_FX 池峰值 烟 %d/%d 胎印 %d/%d 实例数 %d %d %s"), Mp, MaxPuff, Mx, MaxSeg, Smoke->GetInstanceCount(), Tread->GetInstanceCount(), Mp <= MaxPuff && Mx <= MaxSeg ? TEXT("通过") : TEXT("超限")); ++St; Cs = 0; T = 0; } return false;
	}
	if (St == NC * 4 + 1)   // 滑行中重置到 30 m 外与 2 m 外：旧印保留，不出现跨越段
	{
		C->KeyThrottle = 0; C->KeySteer = 0; if (Cs == 0) { ClearAll(); Zero(); Tele(90); Cs = 1; return true; } C->bKeyHand = true; if (Cs <= 4 && T > 1.f) { S0 = SegUsed(); UE_LOG(LogTemp, Display, TEXT("SA_FX 重置前 %d：胎印 %d 段 车速 %.0f 功率 %.0f %.0f %.0f %.0f kW 离镜头 %.0f m 手刹 %d"), Cs, S0, C->Kmh(), PowerKw[0], PowerKw[1], PowerKw[2], PowerKw[3], FVector::Dist(Eye, C->GetActorLocation()) / 100, C->Chassis->Cmd.bHand); const FVector P = C0 + FVector(0, Cs % 2 ? 3000 : 3200, 0); const FTransform X(FRotator::ZeroRotator, P + FVector(Cs * 300, 0, 0)); C->ResetTo(X); C->bParked = false; C->Chassis->Teleport(X, 2500); ++Cs; T = 0; }
		if (Cs == 5 && T > 1.5f) { float Lg = 0; for (int32 K = 0; K < MaxSeg; ++K) if (SegDie[K] > Now) { const float* D = &Tread->PerInstanceSMCustomData[K * NS]; Lg = FMath::Max(Lg, D[15]); } UE_LOG(LogTemp, Display, TEXT("SA_FX 重置 4 次：重置前已有 %d 段仍在（现 %d），最长一段 %.2f m %s"), S0, SegUsed(), Lg, S0 >= 20 && SegUsed() >= S0 && Lg < 2.2f ? TEXT("通过") : TEXT("不通过")); ++St; Cs = 0; T = 0; } return false;
	}
	if (St == NC * 4 + 2) { C->bKeyHand = false; if (Cs == 0) { const FTransform X(FRotator::ZeroRotator, C0 + FVector(20000, 0, 0)); C->ResetTo(X); S0 = SegUsed(); Cs = 1; T = 0; } if (T > 2) { UE_LOG(LogTemp, Display, TEXT("SA_FX 驶离 200 m：胎印 %d → %d %s；贴合误差 均 %.2f 最大 %.2f cm（%d 点）"), S0, SegUsed(), SegUsed() == 0 ? TEXT("通过") : TEXT("不通过"), GapSum / FMath::Max(GapN, 1), GapMax, GapN); ++St; Cs = 0; T = 0; } return false; }
	if (St == NC * 4 + 3)   // 真实草坡泥地：打滑但不出烟、不留印
	{
		static double H0 = 0; if (Cs == 0)
		{
			bool b = false; FTransform X; for (int32 I = 0; I < G->Route.Num() && !b; I += 7) for (float Y : { 1200.f, 2000.f, 3200.f, 5000.f, -1200.f, -2000.f, -3200.f, -5000.f }) { const FVector P = G->Route.Pos[I] + FVector(-G->Route.Dir(I).Y, G->Route.Dir(I).X, 0) * Y; FHitResult H; if (!GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 200), P - FVector(0, 0, 4000), ECC_Visibility)) continue; const auto* M = Cast<UStaticMeshComponent>(H.GetComponent()); if (!M || !M->GetStaticMesh() || SASurfName(M->GetStaticMesh()->GetName()) != TEXT("W_terrain") || H.ImpactNormal.Z < .9f || H.ImpactPoint.Z < 200 || !C->Settle(H.ImpactPoint, 0, X)) continue; b = true; break; }
			if (!b) { UE_LOG(LogTemp, Error, TEXT("SA_FX 找不到可停车的地形")); FPlatformMisc::RequestExit(false); return true; } Pick(TEXT("e46gtr")); ClearAll(); Zero(); C->ResetTo(X); C->bParked = false; Cs = 1; return true;
		}
		C->KeyThrottle = 1; H0 = 0; for (const auto& W : C->Sim().w) H0 += W.heat; Vm = FMath::Max(Vm, float(C->Sim().w[2].slip));
		static float Tn = 0; if (T < .1f) Tn = 0; if (T > Tn) { Tn = T + .4f; const auto& W = C->Sim().w; FHitResult H; const FVector P = U3(W[2].point); GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 30), P - FVector(0, 0, 30), ECC_Visibility, FCollisionQueryParams(NAME_None, false, C)); const auto* M = Cast<UStaticMeshComponent>(H.GetComponent()); UE_LOG(LogTemp, Display, TEXT("SA_FX 地面 %.1f s 附着 %.2f %.2f %.2f %.2f 左后轮下 %s 烟 %d 印 %d 位置 %s"), T, W[0].mu, W[1].mu, W[2].mu, W[3].mu, M && M->GetStaticMesh() ? *M->GetStaticMesh()->GetName() : TEXT("无"), Puffs[2], Segs[2], *C->GetActorLocation().ToCompactString()); }
		if (T > 2.5f) { const int32 Np = Puffs[0] + Puffs[1] + Puffs[2] + Puffs[3], Ns = Segs[0] + Segs[1] + Segs[2] + Segs[3]; UE_LOG(LogTemp, Display, TEXT("SA_FX 草坡泥地全油：附着 %.2f 后轮滑移峰值 %.1f 摩擦功 %.0f kJ 烟团 %d 胎印 %d %s"), C->Sim().w[2].mu, Vm, H0 / 1000, Np, Ns, Np + Ns == 0 && C->Sim().w[2].mu < GripPaved && Vm > 1.5f ? TEXT("通过") : TEXT("不通过")); FPlatformMisc::RequestExit(false); ++St; }
		return false;
	}
	return true;
}

/** 带渲染：真实路面上烧胎、制动，近中远机位，昼、昏、夜；-SAFxPerf 交替开关测帧时间 */
bool ASATireFx::Shots(float Dt)
{
	ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); ASACar* C = G ? G->Car.Get() : nullptr; if (!C || !G->bPlaced) return true; static ACameraActor* Cm = nullptr; static int32 Shot = 0; static FTransform At, Mt; static double R0 = 0; static TArray<float> Ft[2], Gt[2]; static double Lt = 0;
	struct FView { const TCHAR* N; FVector O, L; float Fov; }; static const FView Vw[] = { { TEXT("near"), FVector(-560, -330, 130), FVector(-60, 0, 50), 55 }, { TEXT("side"), FVector(-100, -800, 170), FVector(-120, 0, 60), 55 }, { TEXT("mid"), FVector(-1500, 480, 330), FVector(0, 0, 40), 50 }, { TEXT("far"), FVector(-4600, 0, 900), FVector(0, 0, 40), 40 } };
	auto View = [&](int32 I, const FTransform& X) { Cm->GetCameraComponent()->SetFieldOfView(Vw[I].Fov); const FVector P = X.TransformPosition(Vw[I].O); Cm->SetActorLocationAndRotation(P, (X.TransformPosition(Vw[I].L) - P).Rotation()); };
	auto Snap = [&](const FString& N) { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/fx_%s.png"), *N), false, false); };
	static FString Car, Mode; static bool bPerf = false; static float Sm = 0;
	if (St == -1)
	{
		Car = TEXT("e46gtr"); FParse::Value(FCommandLine::Get(), TEXT("SACar="), Car); bPerf = FParse::Param(FCommandLine::Get(), TEXT("SAFxPerf")); FParse::Value(FCommandLine::Get(), TEXT("SAFxAt="), Sm); int32 I = 0; while (I < G->Route.Num() - 1 && G->Route.S[I] < Sm * 100) ++I; if (!C->Settle(G->Route.Pos[I], G->Route.Dir(I).Rotation().Yaw, At)) At = C->Chassis->GetComponentTransform();
		Cm = GetWorld()->SpawnActor<ACameraActor>(); Cm->GetCameraComponent()->bConstrainAspectRatio = false; if (auto* PC = GetWorld()->GetFirstPlayerController()) { PC->SetViewTarget(Cm); if (PC->GetHUD()) PC->GetHUD()->bShowHUD = false; } R0 = FPlatformTime::Seconds(); St = 0; C->bAutoKeys = true; C->ResetTo(At); return true;
	}
	T += Dt; C->Sim().abs = C->Sim().tcs = false; const TCHAR* TN[] = { TEXT("day"), TEXT("dusk"), TEXT("night") };
	if (St == 0) { View(0, At); if (bPerf && FPlatformTime::Seconds() - R0 > 1) if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("r.DynamicRes.OperationMode"))) V->Set(0, ECVF_SetByConsole); if (FPlatformTime::Seconds() - R0 > 14) { St = 1; T = 0; Cs = 0; } return true; }
	if (bPerf)   // 固定机位、固定分辨率，前轮顶住刹车原地烧胎；每 3 s 切换开关
	{
		C->KeyThrottle = 1; if (T > 3) { T = 0; ++Cs; SetEnabled(Cs % 2 == 0); C->ResetTo(At); C->bParked = false; if (Cs >= 24) { double A[2][2] = {}; for (int32 K = 0; K < 2; ++K) { Ft[K].Sort(); Gt[K].Sort(); A[K][0] = Ft[K][Ft[K].Num() / 2]; A[K][1] = Gt[K][Gt[K].Num() / 2]; } UE_LOG(LogTemp, Display, TEXT("SA_FX 帧时间中位 关 %.2f 开 %.2f 差 %+.2f ms；GPU 关 %.2f 开 %.2f 差 %+.2f ms；帧数 %d/%d 本类 CPU %.3f ms"), A[1][0], A[0][0], A[0][0] - A[1][0], A[1][1], A[0][1], A[0][1] - A[1][1], Ft[1].Num(), Ft[0].Num(), CostMs); FPlatformMisc::RequestExit(false); return true; } }
		const double N = FPlatformTime::Seconds(); if (T > 1.2f) { Ft[Cs % 2].Add((N - Lt) * 1000); Gt[Cs % 2].Add(FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles())); } Lt = N; View(0, C->Chassis->GetComponentTransform()); return false;
	}
	// St 1..3：昼昏夜；每个时段 Cs 0 烧胎近中远侧四张，1 制动后看胎印
	const int32 H = St - 1; if (H >= 3) { FPlatformMisc::RequestExit(false); return true; }
	if (Cs == 0) { if (TActorIterator<ASACity> X(GetWorld()); X) X->SetTime(ESATime(H)); C->SetLamps(H > 0); ClearAll(); C->KeyBrake = 0; C->ResetTo(At); Cs = 1; T = 0; Shot = 0; return true; }
	const FTransform Cx = C->Chassis->GetComponentTransform();
	if (Cs == 1)   // 起步烧胎：1.5 s 起每 0.45 s 一张
	{
		if (T < 1) { View(0, Cx); return false; } C->KeyThrottle = 1; View(FMath::Min(Shot, 3), Cx); static float Tn = 0; if (Shot == 0 && T < 1.1f) Tn = 2.2f; if (T > Tn) { Snap(FString::Printf(TEXT("%s_%s_%s"), *Car, TN[H], Vw[Shot].N)); ++Shot; Tn = T + .5f; if (Shot == 4) { Cs = 2; T = 0; Shot = 0; } } return false;
	}
	if (Cs == 2) { if (T < .2f) { View(3, Cx); return false; } C->KeyThrottle = 0; C->ResetTo(At); C->bParked = false; C->Chassis->Teleport(At, 2400); Cs = 3; T = 0; return true; }
	if (Cs == 3) { C->KeyBrake = 1; if (T < .55f) Mt = Cx; C->KeySteer = T > .5f && T < .7f ? 1 : 0; View(2, Cx); if (Shot == 0 && T > .7f) { Snap(FString::Printf(TEXT("%s_%s_brake"), *Car, TN[H])); Shot = 1; } if (T > 5.5f) { Cs = 4; T = 0; Shot = 0; } return false; }
	// 回看胎印：低角度近、俯视、远
	static const FView Mk[] = { { TEXT("mk_low"), FVector(-520, -30, 105), FVector(200, 0, 0), 60 }, { TEXT("mk_top"), FVector(-180, 0, 420), FVector(-60, 0, 0), 60 }, { TEXT("mk_far"), FVector(-900, 60, 330), FVector(900, 0, 0), 60 }, { TEXT("mk_macro"), FVector(20, -75, 60), FVector(-70, -75, 0), 55 }, { TEXT("mk_macro2"), FVector(17, -75, 60), FVector(-70, -75, 0), 55 } }; const FView& Q = Mk[FMath::Min(Shot, 4)]; Cm->GetCameraComponent()->SetFieldOfView(Q.Fov); { const FVector P = Mt.TransformPosition(Q.O); Cm->SetActorLocationAndRotation(P, (Mt.TransformPosition(Q.L) - P).Rotation()); }
	if (T > .7f) { Snap(FString::Printf(TEXT("%s_%s_%s"), *Car, TN[H], Q.N)); ++Shot; T = 0; if (Shot == 5) { C->KeyBrake = 0; ++St; Cs = 0; if (H == 2) UE_LOG(LogTemp, Display, TEXT("SA_FX 截图完成 贴合误差 均 %.2f 最大 %.2f cm（%d 点）"), GapSum / FMath::Max(GapN, 1), GapMax, GapN); } } return false;
}
