#include "SAAudio.h"
#include "SAAudioMix.h"
#include "SAEngineMap.h"
#include "SACar.h"
#include "SACity.h"
#include "SAStreet.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SAProps.h"
#include "SASettings.h"
#include "SATireFx.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/PointLightComponent.h"
#include "Containers/SpscQueue.h"
#include "Containers/TripleBuffer.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/ScopeExit.h"
#include "Misc/Paths.h"
#if PLATFORM_MAC
#include <time.h>
#endif

/** 游戏线程与音频线程之间的全部共享数据：状态走三缓冲，事件走单写单读队列，都不加锁。 */
struct FSAMixShared
{
	TTripleBuffer<sas::MixIn> In; TSpscQueue<sas::HitIn> Hits; TSpscQueue<sas::EngineSynth*> NewEng, OldEng;
	std::atomic<int32> Pops{ 0 }; std::atomic<float> PopE{ 0 }, Egt{ 0 }, Peak{ 0 }, Reduce{ 0 }; std::atomic<double> Cost{ 0 }, Wall{ 0 }, WorstC{ 0 }, Audio{ 0 }, Worst{ 0 }; std::atomic<int32> Blocks{ 0 }, Rate{ 0 }, Late{ 0 };
	bool bMute = false; TArray<float> Rec; std::atomic<int32> RecN{ 0 }; TArray<sas::EngineIn> Log; TArray<int32> LogN; std::atomic<int32> LogC{ 0 }; TArray<float> Eng;
	~FSAMixShared() { sas::EngineSynth* E = nullptr; while (NewEng.Dequeue(E)) delete E; while (OldEng.Dequeue(E)) delete E; }
};

namespace
{
	double CpuNow() {
#if PLATFORM_MAC
		return double(clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID)) * 1e-9;   // 只算本线程真正占用的 CPU，不受其他进程抢占影响
#else
		return FPlatformTime::Seconds();
#endif
	}
	class FSAMixGen : public ISoundGenerator
	{
	public:
		FSAMixGen(TSharedPtr<FSAMixShared, ESPMode::ThreadSafe> InSh, float Sr) : Sh(InSh), Rate(Sr) { Mix.init(Sr); Sh->Rate = int32(Sr); if (Sh->Eng.Num()) Mix.tap = Sh->Eng.GetData(), Mix.tapMax = Sh->Eng.Num(); }
		virtual int32 GetDesiredNumSamplesToRenderPerCallback() const override { return 1024; }   // 512 帧
		virtual int32 OnGenerateAudio(float* Out, int32 N) override
		{
			const double T0 = FPlatformTime::Seconds(), C0 = CpuNow(); sas::EngineSynth* E = nullptr; if (!Pend && Sh->NewEng.Dequeue(E)) Pend.reset(E); if (Pend) { Mix.setEngine(Pend); if (Pend) Sh->OldEng.Enqueue(Pend.release()); }   /* 连续换车：还没换入的旧请求作废 */ if (Mix.wantOld()) Sh->OldEng.Enqueue(Mix.old.release());
			sas::HitIn H; while (Sh->Hits.Dequeue(H)) Mix.hit(H);
			if (Sh->In.IsDirty()) { Sh->In.SwapReadBuffers(); const sas::MixIn& I = Sh->In.Read(); Last = I.eng; Mix.set(I); if (const int32 K = Sh->LogC; K < Sh->Log.Num() && Mix.engine()) { Sh->Log[K] = I.eng; Sh->LogN[K] = Mix.tapN / 3; Sh->LogC = K + 1; } }
			const bool b0 = !Mix.engine(); Mix.render(Out, N / 2); if (b0 && Mix.engine() && Sh->Log.Num() && Sh->LogC == 0) { Sh->Log[0] = Last; Sh->LogN[0] = 0; Sh->LogC = 1; }   // 首台发动机换入时用的输入
			if (const int32 R = Sh->RecN; R < Sh->Rec.Num()) { const int32 C = FMath::Min(N, Sh->Rec.Num() - R); FMemory::Memcpy(&Sh->Rec[R], Out, C * sizeof(float)); Sh->RecN = R + C; }
			if (Sh->bMute) FMemory::Memzero(Out, N * sizeof(float));
			if (const sas::EngineSynth* X = Mix.engine()) { Sh->PopE = X->popE; Sh->Pops = X->pops; Sh->Egt = X->egt; } Sh->Peak = FMath::Max(Sh->Peak.load(), Mix.peak); Mix.peak = 0; Sh->Reduce = FMath::Min(Sh->Reduce.load(), Mix.reduce); Mix.reduce = 0;
			const double D = FPlatformTime::Seconds() - T0, A = N / 2 / double(Rate); const double Dc = CpuNow() - C0; Sh->Cost = Sh->Cost + Dc; Sh->Wall = Sh->Wall + D; Sh->WorstC = FMath::Max(Sh->WorstC.load(), Dc); Sh->Audio = Sh->Audio + A; Sh->Worst = FMath::Max(Sh->Worst.load(), D); ++Sh->Blocks; if (D > A) ++Sh->Late; return N;
		}
	private:
		TSharedPtr<FSAMixShared, ESPMode::ThreadSafe> Sh; float Rate; sas::Mixer Mix; std::unique_ptr<sas::EngineSynth> Pend; sas::EngineIn Last;
	};
	const std::map<std::string, sas::EngineSpec>& Specs() { static std::map<std::string, sas::EngineSpec> M; if (M.empty()) { FString S; FFileHelper::LoadFileToString(S, *(FPaths::ProjectContentDir() / TEXT("Data/sound.txt"))); M = sas::EngineSpec::load(TCHAR_TO_UTF8(*S)); if (M.empty()) { UE_LOG(LogTemp, Error, TEXT("SA_SND sound.txt 读取失败")); M["?"].order = { 1, 3, 4, 2 }; M["?"].bank = { 0, 0, 0, 0 }; } } return M; }
}

ISoundGeneratorPtr USAMixSynth::CreateSoundGenerator(const FSoundGeneratorInitParams& P) { return Sh ? MakeShared<FSAMixGen, ESPMode::ThreadSafe>(Sh, P.SampleRate) : ISoundGeneratorPtr(); }

ASAAudio::ASAAudio()
{
	PrimaryActorTick.bCanEverTick = PrimaryActorTick.bTickEvenWhenPaused = true; PrimaryActorTick.TickGroup = TG_PostUpdateWork; RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root")); Synth = CreateDefaultSubobject<USAMixSynth>(TEXT("Synth")); Synth->SetupAttachment(RootComponent);
	Flash = CreateDefaultSubobject<UPointLightComponent>(TEXT("Flash")); Flash->SetupAttachment(RootComponent); Flash->bUseInverseSquaredFalloff = false; Flash->LightFalloffExponent = 4.f; Flash->SetLightColor(FLinearColor(1, .42f, .12f)); Flash->SetAttenuationRadius(170.f); Flash->SetCastShadows(false); Flash->SetVisibility(false);
}

void ASAAudio::BeginPlay()
{
	Super::BeginPlay(); Sh = MakeShared<FSAMixShared, ESPMode::ThreadSafe>(); const TCHAR* C = FCommandLine::Get(); Sh->bMute = FParse::Param(C, TEXT("SAMute"));
	if (FParse::Value(C, TEXT("SARec="), Rec)) { float S = 40; FParse::Value(C, TEXT("SARecSec="), S); const int32 N = int32(S * 48000); Sh->Rec.SetNumZeroed(N * 2); Sh->Eng.SetNumZeroed(N * 3); Sh->Log.SetNum(int32(S * 130)); Sh->LogN.SetNum(int32(S * 130)); }
	Synth->Sh = Sh; Synth->Start(); if (!Synth->IsPlaying()) UE_LOG(LogTemp, Display, TEXT("SA_SND 没有音频设备，本次不发声"));
}
void ASAAudio::EndPlay(const EEndPlayReason::Type R) { Report(true); SaveRec(); Synth->Stop(); Super::EndPlay(R); }

void ASAAudio::OnHit(UPrimitiveComponent*, AActor* O, UPrimitiveComponent* C, FVector Imp, const FHitResult& H)
{
	ASACar* K = Car.Get(); if (!K || K->bGarage || K->bFrozen) return; const float J = Imp.Size() * .01f, M = float(K->Sim().s.mass), E = J * J / (2 * M), Sp = K->GetVelocity().Size() * .01f; const bool bFlat = FMath::Abs(H.ImpactNormal.Z) > .8f; if (!bFlat || Sp > 2) Scrape = FMath::Max(Scrape, FMath::Clamp(J / 260, 0.f, 1.f) * FMath::Clamp(Sp / 14, 0.f, 1.f));
	if (E < 25 || (Now - HitT < .10 && E < HitE * 2.5f)) return; HitT = Now; HitE = E; const ASAProp* P = Cast<ASAProp>(O); sas::HitIn X; X.energy = E; X.kind = Cast<USAChassis>(C) ? 1 : P ? (P->Mass < 40 ? 2 : 3) : 0; X.dist = FVector::Dist(LastEar, H.ImpactPoint) * .01f; X.pan = float(FMath::Clamp(K->GetActorTransform().InverseTransformPosition(H.ImpactPoint).Y / 90, -1., 1.)); if (P && !P->bDyn) X.energy *= .6f; Sh->Hits.Enqueue(X);
}

/** 顶盖与侧墙：每帧只发一条射线，轮流更新，供隧道、桥下混响使用 */
void ASAAudio::Probe(const FVector& P)
{
	const int32 I = ProbeAt++ % 5; const ASACar* K = Car.Get(); const FVector R = K->GetActorRightVector(), F = K->GetActorForwardVector(), D = I < 3 ? FVector(0, 0, 1) + F * (I == 1 ? .5f : I == 2 ? -.5f : 0) : R * (I == 3 ? -1 : 1) + FVector(0, 0, .12f); const float L = I < 3 ? 1600 : 3000; FHitResult H; const bool b = GetWorld()->LineTraceSingleByChannel(H, P, P + D.GetSafeNormal() * L, ECC_Visibility, FCollisionQueryParams(NAME_None, false, K));
	if (I < 3) Up[I] = b ? FMath::Clamp(1.15f - H.Distance / 1600, 0.f, 1.f) : 0; else Wall[I - 3] = b ? H.Distance * .01f : 40;
}

void ASAAudio::Tick(float Dt)
{
	const double Tk = FPlatformTime::Seconds(); ON_SCOPE_EXIT { TickS += FPlatformTime::Seconds() - Tk; ++TickN; }; Super::Tick(Dt); Now += Dt; ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); if (!G || !G->Car) return; const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || !PC->PlayerCameraManager) return; ASACar* K = G->Car;
	if (Car != K) { if (ASACar* Old = Car.Get()) Old->Chassis->OnComponentHit.RemoveDynamic(this, &ASAAudio::OnHit); Car = K; K->Chassis->OnComponentHit.AddUniqueDynamic(this, &ASAAudio::OnHit); CarId.Reset(); } if (!City.IsValid()) if (TActorIterator<ASACity> I(GetWorld()); I) City = *I;
	{ sas::EngineSynth* E = nullptr; while (Sh->OldEng.Dequeue(E)) delete E; }
	const sa::Vehicle& V = K->Sim(); if (CarId != K->Chassis->CarId && !V.s.gears.empty() && Sh->Rate > 0)
	{
		CarId = K->Chassis->CarId; const auto& M = Specs(); auto It = M.find(TCHAR_TO_UTF8(*CarId)); if (It == M.end()) { UE_LOG(LogTemp, Warning, TEXT("SA_SND sound.txt 没有 %s，用通用直四"), *CarId); It = M.begin(); } sas::EngineSpec S = It->second; sas::useSpec(S, V.s);
		auto* E = new sas::EngineSynth; E->init(S, float(Sh->Rate.load()), 7); Sh->NewEng.Enqueue(E); Pops = 0; Flash->AttachToComponent(K->GetRootComponent(), FAttachmentTransformRules::KeepRelativeTransform); Flash->SetRelativeLocation(FVector(-V.s.L * 50 - 12, S.tipY * 100, 34)); UE_LOG(LogTemp, Display, TEXT("SA_SND 车声 %s %d 缸%s 采样率 %d"), *CarId, S.cyl, S.rotary ? TEXT("(转子)") : TEXT(""), Sh->Rate.load());
	}
	const FVector Ear = PC->PlayerCameraManager->GetCameraLocation(), Rt = PC->PlayerCameraManager->GetCameraRotation().RotateVector(FVector::RightVector), P = K->GetActorTransform().TransformPosition(FVector(0, 0, 60)), Vel = K->GetVelocity(); LastEar = Ear; const FVector To = P - Ear; const FSASettings& S = FSASettings::Get(); const auto& D = K->Chassis->Drv; const auto& C = K->Chassis->Cmd;
	const bool bPause = GetWorld()->IsPaused() || S.bMenuOpen, bSee = K->CamMode >= 2 && To.SizeSquared() < 350 * 350 && !K->bGarage; bool bAttr = false;
#if SA_HAS_ATTRACT
	bAttr = G->bAttract;
#endif
	if (!bPause) Probe(P + FVector(0, 0, 60)); Enc += (((Up[0] + Up[1] + Up[2]) / 3) - Enc) * FMath::Min(Dt * 4, 1.f); Scrape *= FMath::Exp(-Dt / .07f);
	sas::MixIn I; const double Th = C.bDirect || !bPause ? D.throttle : 0; I.eng = sas::mapEngine(V, Th, D.brake, FMath::Clamp(Dt, .012f, .05f)); I.dist = FMath::Max(float(To.Size()) * .01f, 3.2f); const FVector N = To.GetSafeNormal(); I.pan = float(N | Rt); I.behind = float(N | K->GetActorForwardVector()); I.inside = bSee ? (K->CamMode == 3 ? 1.f : .85f) : 0; I.enclosed = Enc; I.wall = FMath::Min(Wall[0], Wall[1]); I.speed = float(Vel.Size()) * .01f; I.scrape = Scrape;
	for (int32 W = 0; W < 4; ++W) { const sa::Wheel& X = V.w[W]; if (!X.contact) continue; auto& O = I.w[W]; O.slip = float(FMath::Sqrt(X.slipX * X.slipX + X.slipY * X.slipY)); O.power = float(FMath::Abs(X.fx * X.slipX) + FMath::Abs(X.fy * X.slipY)) * .001f; O.load = float(X.fz / FMath::Max(V.Fs[W / 2], 1.)); O.rough = X.mu < .85 ? 1 : 0; }
	// ---- 换挡、手刹
	if (V.shiftT > 0 && !bShift && !bPause) { sas::HitIn H; H.kind = 4; H.dist = I.dist; Sh->Hits.Enqueue(H); } bShift = V.shiftT > 0; if (C.bHand != bHand) { if (!bFirst && !bPause) { if (C.bHand && !K->bParked) Clicks = 4; else if (!C.bHand) { sas::HitIn H; H.kind = 6; H.dist = I.dist; Sh->Hits.Enqueue(H); } } bHand = C.bHand; } ClickT -= Dt; if (Clicks > 0 && ClickT <= 0) { --Clicks; ClickT = .038f; sas::HitIn H; H.kind = 5; H.dist = I.dist; Sh->Hits.Enqueue(H); }
	// ---- 车流与轻轨：取最近的几个，多普勒按相对速度算
	const FVector EarV = bAttr ? FVector::ZeroVector : Vel; auto Dop = [&](const FVector& Pn, const FVector& Vn) { const FVector U = (Pn - Ear).GetSafeNormal(); return FMath::Clamp((343 + float(EarV | U) * .01f) / (343 + float(Vn | U) * .01f), .7f, 1.4f); };
	if (City.IsValid())
	{
		static TArray<ASACity::FHeard> L; L.Reset(); City->Hear(Ear, 9000, L); City->HearNpc(Ear, 9000, L);
#if SA_NPC_SLIP
		static TArray<FSlip> Sl; Sl.Reset(); City->SlipSources(Ear, 9000, Sl); for (const FSlip& X : Sl) for (ASACity::FHeard& Y : L) if (FVector::DistSquared(X.P[0], Y.P) < 300 * 300) Y.Slip = FMath::Max(Y.Slip, X.Slip);
#endif
		L.Sort([&](const ASACity::FHeard& A, const ASACity::FHeard& B) { return FVector::DistSquared(A.P, Ear) < FVector::DistSquared(B.P, Ear); });
		for (int32 J = 0; J < FMath::Min(L.Num(), sas::MaxNpc); ++J)
		{
			const ASACity::FHeard& X = L[J]; FNpc& Q = Npc.FindOrAdd(X.Id); const float Sp = float(X.V.Size()) * .01f; if (Q.Seen < Now - 1 || bPause) Q.V = Sp; const float Ac = Dt > 1e-4f ? (Sp - Q.V) / Dt : 0; Q.V = Sp; Q.Seen = Now; int32 Gr = 1; float R = 0; for (; Gr < 6; ++Gr) { R = Sp * (Gr == 1 ? 215 : Gr == 2 ? 122 : Gr == 3 ? 82 : Gr == 4 ? 62 : 49); if (R < 2700) break; }
			R = FMath::Max(R, 780.f); Q.Rpm += (R - Q.Rpm) * FMath::Min(Dt * 5, 1.f); Q.Load += (FMath::Clamp(.18f + Sp * .008f + Ac * .30f, .04f, 1.f) - Q.Load) * FMath::Min(Dt * 5, 1.f); auto& O = I.npc[J]; O.id = X.Id; O.rpm = Q.Rpm * (X.bBig ? .65f : 1); O.load = Q.Load; O.speed = Sp; O.dist = float(FVector::Dist(X.P, Ear)) * .01f; O.pan = float((X.P - Ear).GetSafeNormal() | Rt); O.dop = Dop(X.P, X.V); O.slip = X.Slip; O.big = X.bBig;
		}
		if (Npc.Num() > 96) for (auto X = Npc.CreateIterator(); X; ++X) if (X->Value.Seen < Now - 3) X.RemoveCurrent();
		FVector Tp, Tv; if (City->HearTrain(Ear, Tp, Tv)) { const float R = float(FVector::Dist(Tp, Ear)) * .01f; I.train = 1.6f / (1 + R * R / 700); I.trainPan = float((Tp - Ear).GetSafeNormal() | Rt); I.trainV = float(Tv.Size()) * .01f; I.trainDop = Dop(Tp, Tv); }
	}
	if (City.IsValid()) { I.rain = City->Rain * (1 - .85f * City->Cover); I.rainRoof = bSee ? 1 : 0; }
	if (const USAStreet* Q = USAStreet::Of(this)) { FVector Sp, Sv; if (Q->Siren(Ear, Sp, Sv)) { const float R = float(FVector::Dist(Sp, Ear)) * .01f; I.siren = 1 / (1 + R * R / 1400); I.sirenPan = float((Sp - Ear).GetSafeNormal() | Rt); I.sirenDop = Dop(Sp, Sv); } }
	I.river = FMath::Clamp(1.15f - float(Ear.Z) / 6500, .12f, 1.f) * (1 - .8f * Enc); I.city = 1 - .7f * Enc; const bool bUp = G->bPlaced && !K->bFrozen;
	I.vMaster = S.VolMaster * S.VolMaster; I.vEngine = S.VolEngine * S.VolEngine; I.vSfx = S.VolSfx * S.VolSfx; I.car = bPause || bAttr || !bUp ? 0 : K->bGarage ? .45f : 1; I.amb = bPause ? .3f : bAttr ? .5f : K->bGarage ? .4f : 1;
	Sh->In.WriteAndSwap(I); bFirst = !bUp;
	// ---- 回火火光：只在强爆时亮约 40 ms
	if (const int32 Pn = Sh->Pops; Pn != Pops) { if (Pn > Pops && Sh->PopE > .42f && I.car > .5f) { FlashT = Now; Flash->SetIntensity(1.6f * FMath::Min(Sh->PopE.load(), 1.f)); Flash->SetVisibility(true); } Pops = Pn; } static const bool bHold = FParse::Param(FCommandLine::Get(), TEXT("SAFlashHold")); if (bHold) { Flash->SetIntensity(1.6f); Flash->SetVisibility(true); }   // 只供截图检查火光
	if (FlashT > 0 && Now - FlashT > .04) { FlashT = -1; Flash->SetVisibility(false); }
	if (Now - RepT > 10) { RepT = Now; Report(false); }
	if (Rec.Len() && Sh->RecN >= Sh->Rec.Num()) SaveRec();
}

void ASAAudio::Report(bool bEnd)
{
	if (!Sh || Sh->Blocks == 0) return; const double A = FMath::Max(Sh->Audio.load(), 1e-6); UE_LOG(LogTemp, Display, TEXT("SA_SND %s 音频 %.1f s 占用 %.2f%%（每 16.7 ms 帧 %.3f ms）墙钟 %.2f%% 单块最大 CPU %.3f / 墙钟 %.3f ms 超时块 %d / %d 游戏线程每帧 %.3f ms 回火 %d 排温 %.0f 限幅前峰值 %.2f 最大压低 %.1f dB"), bEnd ? TEXT("结束") : TEXT("运行"), A, Sh->Cost / A * 100, Sh->Cost / A * 16.667, Sh->Wall / A * 100, Sh->WorstC * 1000, Sh->Worst * 1000, Sh->Late.load(), Sh->Blocks.load(), TickN ? TickS / TickN * 1000 : 0., Sh->Pops.load(), Sh->Egt.load(), Sh->Peak.load(), Sh->Reduce.load());
}

/** 录音：混音 wav（16 位）、发动机分轨 f32、发动机输入序列 csv */
void ASAAudio::SaveRec()
{
	if (Rec.IsEmpty() || !Sh || Sh->RecN < 100) return; const int32 N = Sh->RecN, B = N * 2, R = Sh->Rate; TArray<uint8> W; auto U = [&](uint32 V, int32 K) { for (int32 I = 0; I < K; ++I) W.Add(uint8(V >> (8 * I))); }; auto T = [&](const char* X) { W.Append(reinterpret_cast<const uint8*>(X), 4); };
	T("RIFF"); U(36 + B, 4); T("WAVE"); T("fmt "); U(16, 4); U(1, 2); U(2, 2); U(R, 4); U(R * 4, 4); U(4, 2); U(16, 2); T("data"); U(B, 4); for (int32 I = 0; I < N; ++I) U(uint16(int16(FMath::RoundToInt(FMath::Clamp(Sh->Rec[I], -1.f, 1.f) * 32767))), 2); FFileHelper::SaveArrayToFile(W, *(Rec + TEXT(".wav")));
	FFileHelper::SaveArrayToFile(TArrayView<const uint8>(reinterpret_cast<const uint8*>(Sh->Eng.GetData()), Sh->Eng.Num() * 4), *(Rec + TEXT(".eng.f32"))); FString C = TEXT("at,rpm,thr,load,cut,shift,boost,speed,ramp\n"); for (int32 I = 0; I < Sh->LogC; ++I) { const auto& E = Sh->Log[I]; C += FString::Printf(TEXT("%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n"), Sh->LogN[I], E.rpm, E.throttle, E.load, E.cut, E.shift, E.boost, E.speed, E.ramp); } FFileHelper::SaveStringToFile(C, *(Rec + TEXT(".csv")));
	UE_LOG(LogTemp, Display, TEXT("SA_SND 录音 %.1f s → %s.wav"), N / 2 / float(R), *Rec); Rec.Reset();
}
