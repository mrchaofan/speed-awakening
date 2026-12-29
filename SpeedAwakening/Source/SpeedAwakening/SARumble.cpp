#include "SARumble.h"
#include "SACar.h"
#include "SAGameMode.h"
#include "SASettings.h"
#include "SAShell.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"

void USARumble::OnHit(UPrimitiveComponent*, AActor*, UPrimitiveComponent*, FVector Imp, const FHitResult& H)
{
	if (const ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); G && G->Car && FMath::Abs(H.ImpactNormal.Z) < .75f) Bump = FMath::Max(Bump, float(Imp.Size()) * .01f / float(G->Car->Sim().s.mass));
}

void USARumble::Tick(float Dt)
{
	Super::Tick(Dt); ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!G || !G->Car || !PC || Dt <= 0) return; const ASACar* C = G->Car; const FSASettings& S = FSASettings::Get(); const auto& M = C->Sim();
	if (Bound != C->Chassis) { if (Bound.IsValid()) Bound->OnComponentHit.RemoveDynamic(this, &USARumble::OnHit); Bound = C->Chassis; Bound->OnComponentHit.AddDynamic(this, &USARumble::OnHit); Bump = 0; }
	static const bool bTest =
#if UE_BUILD_SHIPPING
		false;
#else
		FParse::Param(FCommandLine::Get(), TEXT("SARumbleTest"));
#endif
	Clock += Dt; const float V = FMath::Abs(float(M.vx)); const FVector Ve = C->GetVelocity(); const float Dv = float((Ve - V0).Size()) / 100 / FMath::Max(Dt, 1 / 120.f) / 9.81f; V0 = Ve;   // 速度突变，单位 g
	float Rd = 0, Lk = 0, Sl = 0; int32 N = 0; for (const auto& W : M.w) if (W.contact)
	{
		++N; Rd += FMath::Min(FMath::Abs(float(W.compV)) * .55f, .6f); if (V > 3 && C->Chassis->Drv.brake > .05 && W.kappa < -.5) Lk += .25f; const float Sp = float(FMath::Sqrt(W.slipX * W.slipX + W.slipY * W.slipY)); Sl += .25f * FMath::Clamp((Sp - 2.f) / 10.f, 0.f, 1.f);
	}
	const bool bLive = !C->bParked && !C->bGarage && !C->bFrozen && !S.bMenuOpen; Road = !bLive ? 0 : FMath::Clamp(V / 60, 0.f, 1.f) * .10f * N / 4 + Rd / 4; Lock = bLive ? Lk : 0; Slide = bLive ? Sl : 0;
	Hit = FMath::Max(Hit - Dt * 3.2f, 0.f); if (bLive && Dv > 3.5f) Hit = FMath::Max(Hit, FMath::Clamp((Dv - 2) / 22, .12f, 1.f));   // 轮胎最多给 2 g 左右，更大的只能是撞击
	if (bLive && Bump > .5f) Hit = FMath::Max(Hit, FMath::Clamp(Bump / 9, .15f, 1.f)); Bump = 0;   // 米/秒
	const float K = S.Rumble, Tr = .75f + .25f * FMath::Sin(Clock * 75);   // 抱死时的抖动
	Low = FMath::Clamp((Hit + Lock * .55f * Tr) * K, 0.f, 1.f); High = FMath::Clamp((Road + Slide * .35f + Hit * .6f) * K, 0.f, 1.f);
	const USAShell* Sh = GetWorld()->GetSubsystem<USAShell>(); if (!bTest && (C->bAutoKeys || !Sh || !Sh->PadLast())) Low = High = 0; Send(PC); if (bTest) Test(Dt, G);
}

/** 两路常驻的动态力反馈，每帧改强度；都为零时停掉，不占手柄 */
void USARumble::Send(APlayerController* PC)
{
	const bool b = Low > .01f || High > .01f; const auto A = b ? (bOn ? EDynamicForceFeedbackAction::Update : EDynamicForceFeedbackAction::Start) : EDynamicForceFeedbackAction::Stop; if (!b && !bOn) return;
	const uint64 L = PC->PlayDynamicForceFeedback(Low, -1, true, false, true, false, A, HLow), H = PC->PlayDynamicForceFeedback(High, -1, false, true, false, true, A, HHigh); if (L) HLow = L; if (H) HHigh = H; bOn = b;
}

/** 直线加速 → 抱死 → 打方向撞墙；逐段记录峰值。再查强度 0 与菜单打开时为零 */
void USARumble::Test(float Dt, ASAGameMode* G)
{
#if !UE_BUILD_SHIPPING
	static float T = -1, Pr = 0, Pl = 0, Ps = 0, Ph = 0, PcL = 0, PcH = 0; static int32 St = 0, Bad = 0, W0 = 0; if (!G->bPlaced || GetWorld()->GetTimeSeconds() < 4) return; ASACar* C = G->Car; T += Dt; C->bAutoKeys = true; const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	auto Ck = [&](const TCHAR* N, float X, bool b) { Bad += !b; const TCHAR* R = b ? TEXT("通过") : TEXT("失败"); UE_LOG(LogTemp, Display, TEXT("SA_RUMBLE %s %s %.2f"), R, N, X); }; Pr = FMath::Max(Pr, Road); Pl = FMath::Max(Pl, Lock); Ps = FMath::Max(Ps, Slide); Ph = FMath::Max(Ph, Hit); PcL = FMath::Max(PcL, PC->ForceFeedbackValues.LeftLarge); PcH = FMath::Max(PcH, PC->ForceFeedbackValues.RightSmall); auto Clear = [&] { Pr = Pl = Ps = Ph = PcL = PcH = 0; T = 0; ++St; };
	switch (St)
	{
	case 0: if (T < 1) return; Ck(TEXT("停着不震"), Low + High, Low + High == 0); C->KeyThrottle = .45f; W0 = C->WallHits; Clear(); break;
	case 1: if (T < 3.5f) return; Ck(TEXT("前提：加速段没有碰到东西"), C->WallHits, C->WallHits == W0 && C->Kmh() > 15); Ck(TEXT("行驶时有路面震动"), Pr, Pr > .02f && Pr < .7f); Ck(TEXT("加速不算撞击"), Ph, Ph == 0); FSASettings::Get().bAbs = false; ++FSASettings::Get().Rev; C->KeyThrottle = 0; C->KeyBrake = 1; Clear(); break;   // ABS 默认开，抱死这一段要先关掉
	case 2: if (T < 1.2f) return; Ck(TEXT("前提：刹车段没有碰到东西"), C->WallHits, C->WallHits == W0); Ck(TEXT("抱死有震动"), Pl, Pl > .2f); Ck(TEXT("刹车不算撞击"), Ph, Ph == 0); Ck(TEXT("引擎大马达通道有输出"), PcL, PcL > .05f); C->KeyBrake = 0; C->KeyThrottle = 1; C->KeySteer = 1; Clear(); break;
	case 3: if (T < 14 && (Ph == 0 || PcH < .02f)) return; Ck(TEXT("前提：撞到了墙"), C->WallHits, C->WallHits > W0); Ck(TEXT("撞墙有震动"), Ph, Ph > .1f); Ck(TEXT("引擎小马达通道有输出"), PcH, PcH > .01f); FSASettings::Get().Rumble = 0; Clear(); break;
	case 4: if (T < .3f) return; Ck(TEXT("强度 0 时为零"), Low + High, Low + High == 0); FSASettings::Get().Rumble = .7f; FSASettings::Get().bMenuOpen = true; Clear(); break;
	case 5: if (T < 1) return; Ck(TEXT("菜单打开时为零"), Low + High, Low + High == 0); UE_LOG(LogTemp, Display, TEXT("SA_RUMBLE 结束 失败 %d 项"), Bad); FPlatformMisc::RequestExit(false); ++St; break;
	default: break;
	}
#endif
}
