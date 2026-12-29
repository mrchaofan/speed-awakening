// 比赛层：选路线 → 就位 → 倒数 → 检查点 → 冲线 → 结算。计时只数物理步，过线时刻在两步之间插值，与帧率、暂停无关。
#include "SARace.h"
#include "SAShell.h"
#include "SACar.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SARacePage.h"
#include "SASettings.h"
#include "SASpots.h"
#include "SAStreet.h"
#include "Camera/PlayerCameraManager.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Font.h"
#include "EngineUtils.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Sound/SoundWaveProcedural.h"

namespace
{
	const FLinearColor Cy(.2f, .9f, 1), Wh(1, 1, 1), Mg(1, .25f, .6f), Am(1, .72f, .1f), Gd(.3f, 1, .55f), Gr(.75f, .78f, .8f);
	constexpr double CountS = 4.0;   // 就位后 1 秒，再数 3、2、1
	class FRaceIn : public IInputProcessor
	{
	public:
		TWeakObjectPtr<USARace> M; virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}
		virtual bool HandleKeyDownEvent(FSlateApplication&, const FKeyEvent& E) override { const FKey K = E.GetKey(); if (!M.IsValid() || ((E.IsControlDown() || E.IsCommandDown() || E.IsAltDown()) && !K.IsGamepadKey())) return false; return M->OnKey(K, E.IsRepeat()); }
		virtual bool HandleKeyUpEvent(FSlateApplication&, const FKeyEvent& E) override { return M.IsValid() && M->OnKeyUp(E.GetKey()); }
		virtual const TCHAR* GetDebugName() const override { return TEXT("SARace"); }
	};
	FString KeyText(ESAKey X) { const FKey K = FSASettings::Get().K(X); return K == EKeys::BackSpace ? FString(TEXT("退格")) : K == EKeys::SpaceBar ? FString(TEXT("空格")) : K == EKeys::Enter ? FString(TEXT("回车")) : K.GetDisplayName(false).ToString(); }
	/** 其他模块合并进来才有的成员：有就用，没有就跳过，不必改宏 */
	template <class E> FString MapKey() { if constexpr (requires { E::Map; }) return KeyText(E::Map); else return FString(); }
}

// ---------------------------------------------------------------- 资料

const TArray<FSARouteInfo>& FSARouteInfo::All()
{
	static const TArray<FSARouteInfo> A = {
		{ 1, TEXT("李子坝全环"), TEXT("旗舰路线。滨江起步，过轻轨桥下和螺旋匝道爬到山腰，连续发卡弯后从高架俯冲回江边。上下落差最大，考验爬坡动力和长下坡刹车。") },
		{ 3, TEXT("滨江短环"), TEXT("江边直道接正街缓坡，圈短、速度高。只有一处大回头弯和一处匝道重刹，适合熟悉车和刷圈速。") },
		{ 7, TEXT("两江跨越环"), TEXT("最长的一条。沿江西行，上桥跨到对岸，穿过老街再绕回来。高速直道与直角弯交替，尾速和刹车一样重要。") },
		{ 9, TEXT("朝天门两江环"), TEXT("围着朝天门转一圈：长江滨江路、码头江尖、嘉陵江滨江路、过江隧道。起伏小，弯道宽，比的是出弯速度。") },
		{ 10, TEXT("天际云廊环"), TEXT("从高架云廊出发，绕汇流螺旋塔一路盘旋下到江面，再爬回天上。弯最多、路最窄，轻巧的车占便宜。") } }; return A;
}
const FSARouteInfo& FSARouteInfo::Of(int32 Id) { for (const auto& X : All()) if (X.Id == Id) return X; return All()[0]; }

USARace* USARace::Of(const UObject* W) { const UWorld* X = W ? W->GetWorld() : nullptr; return X ? X->GetSubsystem<USARace>() : nullptr; }
bool USARace::Wanted() { const TCHAR* C = FCommandLine::Get(); return FCString::Stristr(C, TEXT("-SARaceTest")) || FCString::Stristr(C, TEXT("-SAStreetTest")) || (!FSASettings::Auto() && !FCString::Stristr(C, TEXT("-SAMemTest"))); }
int32 USARace::BootRoute() { int32 R = 0; if (!FParse::Value(FCommandLine::Get(), TEXT("SARoute="), R) && Wanted() && !FSASave::Off()) R = FSASave::Get().Route; for (const auto& X : FSARouteInfo::All()) if (X.Id == R) return R; return R > 0 && FParse::Value(FCommandLine::Get(), TEXT("SARoute="), R) ? R : 1; }
FString USARace::Clk(double T, bool bSign) { const int64 Ms = FMath::RoundToInt64(FMath::Abs(T) * 1000); const FString S = Ms >= 60000 || !bSign ? FString::Printf(TEXT("%lld:%02lld.%03lld"), Ms / 60000, Ms / 1000 % 60, Ms % 1000) : FString::Printf(TEXT("%lld.%03lld"), Ms / 1000, Ms % 1000); return bSign ? (T < 0 ? TEXT("−") : TEXT("+")) + S : S; }

bool USARace::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && Wanted() && Super::ShouldCreateSubsystem(Outer); }
ASAGameMode* USARace::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
APlayerController* USARace::Player() const { return GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr; }
FString USARace::CarId() const { const ASAGameMode* X = Game(); return X && X->Car ? X->Car->Vis->Spec().Id : FString(TEXT("e46gtr")); }

/** 片头播放中、正在进出片头 */
bool USARace::Title() const { const ASAGameMode* X = Game(); return X && (X->bAttract || (X->Car && X->Car->bViewLock)); }

void USARace::LoadData()
{
	TArray<FString> L, W; FFileHelper::LoadFileToStringArray(L, *(FPaths::ProjectContentDir() / TEXT("Data/race.txt"))); if (!L.Num()) UE_LOG(LogTemp, Error, TEXT("SA_RACE race.txt 读取失败，没有奖牌目标"));
	for (const FString& X : L)
	{
		W.Reset(); X.ParseIntoArrayWS(W); if (W.Num() < 3 || W[0].StartsWith(TEXT("#"))) continue; const int32 R = FCString::Atoi(*W[1]);
		if (W[0] == TEXT("class")) Cls.Add(W[1], FCString::Atoi(*W[2])); else if (W[0] == TEXT("rec")) Rec.Add(R, TArray<FString>(&W[2], W.Num() - 2));
		else if (W[0] == TEXT("target") && W.Num() >= 8) { TArray<float>& T = Tgt.Add(R * 8 + FCString::Atoi(*W[2])); for (int32 I = 3; I < 8; ++I) T.Add(FCString::Atof(*W[I])); }   // 金 银 铜 第一段占比 前两段占比
	}
	for (const auto& X : FSARouteInfo::All())
	{
		auto R = MakeShared<FSARoute>(); if (!R->Load(FString::Printf(TEXT("route%d.bin"), X.Id))) { UE_LOG(LogTemp, Error, TEXT("SA_RACE 路线 %d 读取失败"), X.Id); continue; } Rts.Add(X.Id, R);
		// 光圈在起跑线前 12 m；路线 3 与 7 从同一处发车，7 的光圈往后退 60 m，免得叠在一起
		const int32 I = R->Ahead(0, R->Length - (X.Id == 7 ? 7200.f : 1200.f)); StartL.Add({ X.Id, X.Name, R->Pos[I], float(R->Dir(I).Rotation().Yaw) });
	}
}
void USARace::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!Game() || sashell::Broken()) return; Font = LoadObject<UFont>(nullptr, TEXT("/Engine/EngineFonts/Roboto.Roboto")); LoadData(); Sel = Cur = BootRoute(); FActorSpawnParameters P; P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; Fx = W.SpawnActor<ASARaceFx>(ASARaceFx::StaticClass(), FTransform::Identity, P);
	if (FSlateApplication::IsInitialized()) { const TSharedRef<FRaceIn> X = MakeShared<FRaceIn>(); X->M = this; In = X; FSlateApplication::Get().RegisterInputPreProcessor(In, 0); }
}
void USARace::Deinitialize()
{
	if (Page) ClosePage(); if (FSASave::Get().bDirty) FSASave::Get().Save(); if (In && FSlateApplication::IsInitialized()) FSlateApplication::Get().UnregisterInputPreProcessor(In); In.Reset(); Super::Deinitialize();
}

// ---------------------------------------------------------------- 进出赛事

void USARace::Say(const FString& S, const FLinearColor& C, float Sec) { Msg = S; MsgC = C; MsgT = FPlatformTime::Seconds(); MsgL = Sec; }
void USARace::Select(int32 R) { if (!Rts.Contains(R)) return; Sel = R; FSASave& S = FSASave::Get(); if (S.Route != R) { S.Route = R; S.bDirty = true; } }
void USARace::GoTo(int32 R) { if (!Rts.Contains(R) || !Game() || !Game()->bPlaced || Title()) return; if (bRacing) Leave(); Select(R); Ask = R; bAskRace = false; Step = 0; Ph = EPhase::Prep; bRacing = false; if (Bound.IsValid()) Bound->Chassis->Tape->bOn = false; }
void USARace::Begin(int32 R) { if (!Rts.Contains(R) || !Game() || !Game()->bPlaced || Title()) return; Select(R); Ask = R; bAskRace = true; Step = 0; Ph = EPhase::Prep; bRacing = true; if (Bound.IsValid()) Bound->Chassis->Tape->bOn = false; }
/** 放弃：车留在原地继续漫游，本局不计 */
void USARace::Abort() { if (!bRacing) return; UE_LOG(LogTemp, Display, TEXT("SA_RACE 放弃 路线 %d 用时 %.2f"), Cur, Clock); Leave(); Say(TEXT("已放弃，本局不计成绩"), Gr); }
void USARace::BeginAs(int32 Md, int32 R) { bCup = Md == 3; Mode = bCup ? 1 : Md; if (bCup) { CupI = 0; FMemory::Memzero(CupPt); R = FSARouteInfo::All()[0].Id; } Begin(R); }
void USARace::CupNext() { const auto& A = FSARouteInfo::All(); if (!bCup) return; if (++CupI >= A.Num()) { BeginAs(3, 0); return; } Begin(A[CupI].Id); }
void USARace::Leave()
{
	ClearFoes(); if (bCup) { bCup = false; Mode = 0; }
	bRacing = false; Ph = EPhase::Roam; Rival.Reset(); if (Bound.IsValid()) { Bound->Chassis->Tape->bOn = false; Bound->Chassis->Tape->Hold = 0; } if (Fx) Fx->Clear(); if (City.IsValid()) City->CloseRoad(nullptr); if (Page) ClosePage();
}
bool USARace::NoGarage() { if (bRacing) Say(TEXT("比赛中不能进车库，先放弃或跑完这一局"), Am); return bRacing; }

/** 就位：黑幕下换路线数据、走廊、车流和车的位置，都就绪了才亮 */
void USARace::Prep(float Dt)
{
	ASAGameMode* X = Game(); ASACar* C = X->Car; const double Now = FPlatformTime::Seconds();
	if (Step == 0) { if (X->Car->bGarage) X->SetGarage(false); Veil = FMath::Min(Veil + Dt / .25f, 1.f); if (Veil < 1) return; Step = 1; PrepT0 = Now; return; }
	if (Step == 1)
	{
		if (City.IsValid() && City->CorridorBusy() && Now - PrepT0 < 8) return;   // 上一次换走廊还没收尾，等它完，否则这次会被跳过
		Cur = Ask; X->Route = *Rts[Cur]; X->SecDelta = 0; if (Fx) Fx->Clear(); if (City.IsValid()) { City->CloseRoad(bAskRace && !FSASettings::Get().bRaceCars ? &X->Route : nullptr); City->SetCorridor(X->Route); if (bAskRace) if (const int32 Nm = City->Mend()) UE_LOG(LogTemp, Display, TEXT("SA_RACE 赛前复原街具与护栏 %d"), Nm); }
		const FStart& S = *StartL.FindByPredicate([&](const FStart& Q) { return Q.Route == Cur; }); X->Idx = X->Route.Nearest(S.P); C->Chassis->Cmd = USAChassis::FCmd();
		if (bAskRace) { Course(); FTransform T; const int32 I = X->Route.Ahead(0, X->Route.Length - 1200); if (int32 At; Mode == 1 && Grid(3, T, At)) { C->ResetTo(T); X->Idx = X->Safe = At; X->Stuck = X->WaterT = X->VoidT = 0; } else if (C->Settle(X->Route.Pos[I], X->Route.Dir(I).Rotation().Yaw, T)) { C->ResetTo(T); X->Idx = X->Safe = I; X->Stuck = X->WaterT = X->VoidT = 0; } else X->Place(I); if (Mode == 1) { SpawnFoes(); Prog = Last = X->Idx - (X->Idx > X->Route.Num() / 2 ? X->Route.Num() : 0); } }
		else { FTransform T; if (C->Settle(S.P, S.Yaw, T)) { C->ResetTo(T); X->Safe = X->Idx; } else X->Place(X->Idx); C->bHold = true; }
		X->Trail.Clear(); X->Trail.Q.Add({ C->GetActorLocation(), float(C->GetActorRotation().Yaw) });   // 漫游重置不要回到传送前的地方
		Step = 2; FadeT = Now; return;
	}
	if (Step == 2)
	{
		if ((City.IsValid() && City->CorridorBusy() && Now - PrepT0 < 8) || Now - FadeT < .35) return; Step = 3; UE_LOG(LogTemp, Display, TEXT("SA_RACE %s 路线 %d 黑幕 %.2f s 四轮 %d 离起点 %.2f m"), bAskRace ? TEXT("就位") : TEXT("前往起点"), Cur, Now - PrepT0, C->WheelsOnGround(), FVector::Dist2D(C->GetActorLocation(), X->Route.Pos[0]) / 100);
		if (!bAskRace) { Ph = EPhase::Roam; Still = 0; return; }
		Ph = EPhase::Grid; FSATape& K = *C->Chassis->Tape; FSATape::FS J; while (K.Q.Dequeue(J)) {} StepDt = 1 / 120.; StartN = K.Step + FMath::RoundToInt64(CountS / StepDt); K.Hold = StartN; for (FSAFoe& F : Foes) if (F.Car.IsValid()) { FSATape& Q = *F.Car->Chassis->Tape; Q.Hold = Q.Step + FMath::RoundToInt64(CountS / StepDt); } if (Mode == 2) if (auto* S = USAStreet::Of(this)) { S->Drift.Reset(); S->Drift.Hits = C->WallHits + C->CarHits; } bHave = false; Clock = -CountS; Beat = 9; LastN = 0; K.bOn = true;
	}
}

/** 光门：约每 190 m 一道，数量取 3 的倍数，好让分段线正好落在门上；避开弯心，留在附近最直的地方。最后一道是起终点线 */
void USARace::Course()
{
	const FSARoute& R = Game()->Route; const int32 N = R.Num(), K = FMath::Max(3 * FMath::RoundToInt(R.Length / 19000 / 3), 6); G.Reset(); auto Bend = [&](int32 I) { return FMath::Abs(FMath::FindDeltaAngleDegrees(R.Dir((I + N - 6) % N).Rotation().Yaw, R.Dir((I + 6) % N).Rotation().Yaw)); };
	const ASACar* C = Game()->Car; FCollisionQueryParams Pm(NAME_None, false, C); FHitResult H;
	for (int32 Q = 1; Q <= K; ++Q)
	{
		int32 I = Q == K ? N : Q * N / K; if (Q < K) { const int32 I0 = I; float B = 1e9f; for (int32 D = -9; D <= 9; ++D) if (const float E = Bend((I0 + D + N) % N) + FMath::Abs(D) * .3f; E < B) { B = E; I = I0 + D; } }
		FSAGate X; X.I = I; X.C = R.Pos[I % N]; X.D = R.Dir(I % N); X.R = FVector::CrossProduct(FVector::UpVector, X.D).GetSafeNormal(); const float W = R.Width[I % N] / 2; X.WL = X.WR = W + 35; X.Hw = W + 260;
		for (float Z : { 60.f, 200.f, 400.f }) for (int32 S : { -1, 1 }) if (GetWorld()->LineTraceSingleByChannel(H, X.C + FVector(0, 0, Z), X.C + X.R * (S * (W + 60)) + FVector(0, 0, Z), ECC_Visibility, Pm)) { float& V = S < 0 ? X.WL : X.WR; V = FMath::Clamp(H.Distance - 12, W * .6f, V); }
		X.Top = 540; for (float Y : { -.9f, -.45f, 0.f, .45f, .9f }) { const FVector P = X.C + X.R * (Y < 0 ? X.WL : X.WR) * Y + FVector(0, 0, 150); if (GetWorld()->LineTraceSingleByChannel(H, P, P + FVector(0, 0, 600), ECC_Visibility, Pm)) X.Top = FMath::Min(X.Top, FMath::Max(H.Distance + 150 - 130, 330.)); } G.Add(X);
	}
	SecG[0] = K / 3 - 1; SecG[1] = K * 2 / 3 - 1; Next = 0; Last = Prog = -4; Miss = 0; Skipped.Reset(); bWarn = false; Cum.Reset(); WrongT = OffT = DoneT = Still = 0; SplitT = -100; Fin = FResult(); Fin.Route = Cur; Fin.Mode = Mode; Fin.Car = CarId(); Resets0 = RstN = 0; RstAt = -100000;
	if (const FSABest* B = FSASave::Get().Best(Cur, Fin.Car); B && Mode == 0) Fin.Old = *B; Rec0 = FSAGhost(); Rec0.Car = Fin.Car; Rival = FSASettings::Get().bGhost && Mode == 0 ? FSASave::Get().Ghost(Cur, ClassOf(Fin.Car)) : nullptr; if (Fx) { Fx->Course(R, G); Fx->GhostCar(Rival ? Rival->Car : FString()); }
}

// ---------------------------------------------------------------- 比赛中

void USARace::Drain() { if (!Bound.IsValid()) return; FSATape::FS S; while (Bound->Chassis->Tape->Q.Dequeue(S)) if (Ph == EPhase::Grid || Ph == EPhase::Run) Sample(S); }
void USARace::Sample(const FSATape::FS& S)
{
	StepDt = S.Dt; const double T = (S.N - StartN) * StepDt, T0 = T - StepDt; Clock = T; if (Ph == EPhase::Grid && T >= 0) { Ph = EPhase::Run; Beep(true); UE_LOG(LogTemp, Display, TEXT("SA_RACE 出发 物理步 %lld"), S.N); }
	if (T >= 0)
	{
		if (Rec0.K.Num() < 7000) while (Rec0.K.Num() * FSAGhost::Step <= T + 1e-6) { const float A = bHave ? FMath::Clamp(1 - (T - Rec0.K.Num() * FSAGhost::Step) / StepDt, 0., 1.) : 1; Rec0.K.Add({ bHave ? FMath::Lerp(Prev.P, S.P, A) : S.P, (A > .5f || !bHave ? S.R : Prev.R).Rotator(), S.Steer }); }
		// 两步之间穿过门面：前后两点到门面的有符号距离变号。重置造成的跳动不算
		if (bHave && FVector::DistSquared(Prev.P, S.P) < 90000) for (int32 J = Next; J < FMath::Min(Next + 6, G.Num()) && Ph == EPhase::Run; ++J)
		{
			const FSAGate& X = G[J]; const double A = (Prev.P - X.C) | X.D, B = (S.P - X.C) | X.D; if (A >= 0 || B < 0) continue; const double F = A / (A - B); const FVector P = FMath::Lerp(Prev.P, S.P, F) - X.C; if (FMath::Abs(P | X.R) > X.Hw || P.Z < -300 || P.Z > 450) continue; Cross(J, T0 + F * StepDt); break;
		}
	}
	Prev = S; bHave = true; LastN = S.N;
}
void USARace::Cross(int32 J, double T)
{
	for (int32 I = Next; I < J; ++I) if (!Skipped.Contains(I)) { Skipped.Add(I); ++Miss; } if (J > Next) { Say(FString::Printf(TEXT("漏了 %d 个检查点，本局不计成绩"), Miss), Am, 3.5f); UE_LOG(LogTemp, Display, TEXT("SA_RACE 漏检查点 %d → %d"), Next, J); }
	bWarn = false; if (Fx) Fx->Pass(J); UE_LOG(LogTemp, Verbose, TEXT("SA_RACE 过门 %d %.4f"), J, T);
	for (int32 K = 0; K < 2; ++K) if (Next <= SecG[K] && J >= SecG[K])
	{
		while (Cum.Num() <= K) Cum.Add(float(T)); const float* Tg = Target(Cur, ClassOf(Fin.Car)); const float Ref = Fin.Old.T > 0 ? Fin.Old.Sec[K] : Tg ? Tg[1] * Tg[3 + K] : 0;
		if (Ref > 0) { const double D = T - Ref; bSplitUp = D < 0; Split = FString::Printf(TEXT("%s %s   %s"), bSplitUp ? TEXT("▼ 快") : TEXT("▲ 慢"), *Clk(D, true).Mid(1), Fin.Old.T > 0 ? TEXT("对比最佳") : TEXT("对比银牌")); } else { bSplitUp = true; Split = FString::Printf(TEXT("分段 %d  %s"), K + 1, *Clk(T)); } if (Mode == 0) SplitT = FPlatformTime::Seconds();
	}
	Next = J + 1; if (Next >= G.Num()) Finish(T);
}
void USARace::Finish(double T)
{
	Clock = T; Ph = EPhase::Done; DoneT = 0; Fin.T = float(T); while (Cum.Num() < 2) Cum.Add(float(T)); Fin.Sec[0] = Cum[0]; Fin.Sec[1] = Cum[1]; Fin.Sec[2] = Fin.T; Fin.Missed = Miss; Fin.Resets = Resets0; Fin.bValid = Miss == 0 && T > 10; Bound->Chassis->Tape->bOn = false; if (Fx) Fx->GhostAt(nullptr, FVector::ZeroVector); Beep(true);
	if (Mode > 0) { Score(T); return; } const int32 C = ClassOf(Fin.Car); if (const float* X = Target(Cur, C); X && Fin.bValid) Fin.Medal = T <= X[0] ? 3 : T <= X[1] ? 2 : T <= X[2] ? 1 : 0;
	if (Fin.bValid)
	{
		FSABest B; B.T = Fin.T; FMemory::Memcpy(B.Sec, Fin.Sec, sizeof(B.Sec)); B.Medal = Fin.Medal; FSASave& S = FSASave::Get(); Fin.bNew = S.Record(Cur, Fin.Car, B); const TSharedPtr<FSAGhost> Old = Rival ? Rival : S.Ghost(Cur, C); if ((!Old || Fin.T < Old->Time) && Rec0.K.Num() < 7000) { Rec0.Time = Fin.T; Rec0.Kit = Game()->Car->Vis->Kit; S.PutGhost(Cur, C, Rec0); } S.Save();
	}
	UE_LOG(LogTemp, Display, TEXT("SA_RACE 冲线 路线 %d %s %.4f s 分段 %.3f %.3f 漏 %d 重置 %d 有效 %d 奖牌 %d 破纪录 %d"), Cur, *Fin.Car, T, Fin.Sec[0], Fin.Sec[1], Miss, Resets0, Fin.bValid, Fin.Medal, Fin.bNew);
}
/** 对手赛与漂移赛的结算：不动计时赛的最佳成绩和幽灵车，只记自己的最好名次与最高分 */
void USARace::Score(double T)
{
	FSASave& S = FSASave::Get(); const FString Rk = FString::FromInt(Cur);
	if (Mode == 2) { if (const auto* Q = USAStreet::Of(this)) Fin.Drift = Q->Drift.Total + (Q->Drift.bLost ? 0 : FMath::RoundToFloat(Q->Drift.Live)); Fin.DriftOld = S.Mark(TEXT("drift:") + Rk); if (Fin.bValid) { for (int32 K = 2; K >= 0; --K) if (Fin.Drift >= DriftGoal(Cur, K)) Fin.Medal = 3 - K; Fin.bNew = Fin.Drift > Fin.DriftOld; if (Fin.bNew) S.SetMark(TEXT("drift:") + Rk, Fin.Drift); } }
	else
	{
		const FSARoute& R = Game()->Route; const double M = R.Length / R.Num() / 100; Fin.Rank.Add({ 0, TEXT("你"), Fin.Car, Fin.T, 0 }); for (int32 I = 0; I < Foes.Num(); ++I) Fin.Rank.Add({ I + 1, Foes[I].Name, Foes[I].Id, float(Foes[I].T), Foes[I].T > 0 ? 0 : FMath::Max(FMath::RoundToInt((R.Num() - Foes[I].Prog) * M), 1) });
		const bool bOk = Fin.bValid; Fin.Rank.StableSort([bOk](const FRank& A, const FRank& B) { if (!bOk && (A.Who == 0) != (B.Who == 0)) return B.Who == 0; if ((A.T > 0) != (B.T > 0)) return A.T > 0; return A.T > 0 ? A.T < B.T : A.Left < B.Left; });
		static const int32 Pt[] = { 10, 6, 4, 3 }; for (int32 I = 0; I < Fin.Rank.Num(); ++I) { FRank& Q = Fin.Rank[I]; Q.Pts = Pt[FMath::Min(I, 3)]; if (Q.Who == 0) { Fin.Place = I + 1; if (!bOk) Q.Pts = 0; } if (bCup) CupPt[FMath::Min(Q.Who, 3)] += Q.Pts; } Fin.Medal = bOk && Fin.Place <= 3 ? 4 - Fin.Place : 0;
		if (bOk) { const float V = 5 - Fin.Place; Fin.bNew = V > S.Mark(TEXT("foe:") + Rk); if (Fin.bNew) S.SetMark(TEXT("foe:") + Rk, V); }
		if (bCup && CupI == FSARouteInfo::All().Num() - 1) { int32 P = 1; for (int32 I = 1; I < 4; ++I) P += CupPt[I] > CupPt[0]; if (5 - P > S.Mark(TEXT("cup"))) S.SetMark(TEXT("cup"), 5 - P); UE_LOG(LogTemp, Display, TEXT("SA_RACE 锦标赛结束 第 %d 名 积分 %d / %d %d %d"), P, CupPt[0], CupPt[1], CupPt[2], CupPt[3]); }
	}
	S.Save(); FString Rt; for (const FRank& Q : Fin.Rank) Rt += FString::Printf(TEXT(" [%s %s %.2f 差 %d m %d 分]"), *Q.Name, *Q.Car, Q.T, Q.Left, Q.Pts); UE_LOG(LogTemp, Display, TEXT("SA_RACE 冲线 %s 路线 %d %s %.4f s 漏 %d 重置 %d 名次 %d 漂移 %.0f 奖牌 %d%s"), ModeName(Mode), Cur, *Fin.Car, T, Miss, Resets0, Fin.Place, Fin.Drift, Fin.Medal, *Rt);
}

// ---------------------------------------------------------------- 对手

/** 三个对手开什么车：同档优先，不够就从相邻的档补；每条路线换着来，锦标赛里从头到尾同一组 */
TArray<FString> USARace::Field(int32 R, bool bSame) const
{
	const FString Me = CarId(); const int32 C = ClassOf(Me); TArray<FString> O; for (int32 D : { 0, 1, -1, 2, -2 }) { TArray<FString> A; for (const auto& S : FSACarSpec::All()) if (S.Id != Me && ClassOf(S.Id) == C + D) A.Add(S.Id); A.Sort(); const int32 K = bSame || !A.Num() ? 0 : R % A.Num(); for (int32 I = 0; I < A.Num() && O.Num() < 3; ++I) O.Add(A[(I + K) % A.Num()]); } return O;
}
/** 发车格：0 在最前，线前 12 m，每格退 8 m，左右错开。玩家排最后一格 */
bool USARace::Grid(int32 I, FTransform& T, int32& At) const
{
	const ASAGameMode* X = Game(); const FSARoute& R = X->Route; At = R.Ahead(0, R.Length - 1200 - 800 * I); const FVector Rt = FVector::CrossProduct(FVector::UpVector, R.Dir(At)).GetSafeNormal(); const float Of = FMath::Clamp(R.Width[At] / 2 - 180, 0.f, 190.f) * (I % 2 ? 1 : -1); return X->Car->Settle(R.Pos[At] + Rt * Of, R.Dir(At).Rotation().Yaw, T) || X->Car->Settle(R.Pos[At], R.Dir(At).Rotation().Yaw, T);
}
void USARace::ClearFoes() { for (FSAFoe& F : Foes) if (F.Car.IsValid()) F.Car->Destroy(); Foes.Reset(); }
void USARace::SpawnFoes()
{
	// 配速对着计时赛的奖牌标定（B 档，路线 3、7、9）：.90 快过金牌，.82 在金银牌之间；普通取 .79，新手取 .70
	ClearFoes(); static const float Lv[] = { .70f, .79f, .90f }; const float Pc = Lv[FMath::Clamp(FSASettings::Get().Foe, 0, 2)]; const TArray<FString> Q = Field(Cur, bCup); ASAGameMode* X = Game();
	for (int32 I = 0; I < Q.Num(); ++I)
	{
		FTransform T; int32 At; if (!Grid(I, T, At)) continue; TArray<int32> Kit; Kit.SetNumZeroed(Slot_Num); Kit[Slot_Paint] = 2 + I; ASACar* C = ASACar::SpawnNpc(GetWorld(), Q[I], Kit, T); if (!C) continue; if (FTransform T2; ASACar::SettleOf(GetWorld(), C->Sim(), T.GetLocation(), T.Rotator().Yaw, T2, C)) C->ResetTo(T2); C->SetLamps(X->bNight);
		FSAFoe& F = Foes.AddDefaulted_GetRef(); F.Car = C; F.Id = Q[I]; F.Name = FoeName(I); F.Prog = At - X->Route.Num(); F.D.Begin(Rts[Cur].Get(), At, Pc + (I == 0 ? .02f : I == 1 ? 0.f : -.03f), I == 1 ? .8f : -.8f); UE_LOG(LogTemp, Display, TEXT("SA_FOE %s %s 配速 %.2f"), *F.Name, *F.Id, F.D.Pace);
	}
}
void USARace::FoeTick(float Dt)
{ FSASlow Sl(TEXT("对手"));
	if (!Foes.Num()) return; ASAGameMode* X = Game(); const FSARoute& R = *Rts[Cur]; const int32 N = R.Num(); const bool bGo = Ph == EPhase::Run || Ph == EPhase::Done; TArray<FSADriver::FNear> All; All.Add({ X->Car->GetActorLocation(), X->Car->GetVelocity() }); for (const FSAFoe& F : Foes) if (F.Car.IsValid()) All.Add({ F.Car->GetActorLocation(), F.Car->GetVelocity() }); const int32 Nc = All.Num();
	if (FSASettings::Get().bRaceCars) for (TActorIterator<ASATraffic> T(GetWorld()); T; ++T) if (T->bActive) All.Add({ T->GetActorLocation(), T->GetVelocity() });
	for (int32 I = 0; I < Foes.Num(); ++I)
	{
		FSAFoe& F = Foes[I]; ASACar* C = F.Car.Get(); if (!C) continue; if (!bGo) { C->KeyThrottle = C->KeyBrake = C->KeySteer = 0; continue; } const FVector P = C->GetActorLocation(); TArray<FSADriver::FNear> Nr; for (int32 K = 0; K < All.Num(); ++K) if (FVector::DistSquared(All[K].P, P) < FMath::Square(9000.) && !(K < Nc && FVector::DistSquared(All[K].P, P) < 1)) Nr.Add(All[K]);
		const int32 At = ((F.Prog % N) + N) % N, J = R.Nearest(P, At); int32 D = J - At; if (D > N / 2) D -= N; if (D < -N / 2) D += N; F.Prog += D; if (F.T <= 0 && F.Prog >= N && Ph == EPhase::Run) { F.T = FMath::Max(Clock, 1.); UE_LOG(LogTemp, Display, TEXT("SA_FOE %s %s 冲线 %.2f 重置 %d"), *F.Name, *F.Id, F.T, F.Resets); }
		if (F.T > 0) F.D.Pace = .5f; F.D.Race(*C, Dt, Nr); const bool bOff = FVector::Dist2D(P, R.Pos[J]) > R.Width[J] / 2 + 700 || FMath::Abs(P.Z - R.Pos[J].Z) > 600; F.Stuck = (C->GetVelocity().Size() < 120 && Clock > 3) || C->GetActorUpVector().Z < .3f || bOff || C->Chassis->Hp <= 0 ? F.Stuck + Dt : 0; if (C->Chassis->Hp <= 0 && !C->bWreck) { C->bWreck = true; F.Stuck = FMath::Max(F.Stuck, 1.4f); }   // 血量清零：同一套重置，约 1.6 秒后放回附近赛道
		if (F.Stuck > 3)   // 卡住：放回它自己最后到过的赛道位置，不往前送；镜头看得见就再等一会儿
		{
			if (F.Stuck < 7 && !C->bWreck && City.IsValid() && City->Seen(P, 300)) continue; for (int32 K = 1; K < 14; ++K) { const int32 G0 = R.Ahead(J, R.Length - K * 800); FTransform T; if (!ASACar::SettleOf(GetWorld(), C->Sim(), R.Pos[G0], R.Dir(G0).Rotation().Yaw, T, C) || !X->Vacant(T, 600)) continue; C->Refit(); C->ResetTo(T); F.Prog -= (J - G0 + N) % N; F.D.Idx = G0; F.Stuck = 0; ++F.Resets; UE_LOG(LogTemp, Display, TEXT("SA_FOE %s 重置 %d 里程 %.0f"), *F.Name, F.Resets, R.S[G0] / 100); break; }
		}
	}
}
int32 USARace::Place() const { if (Ph == EPhase::Done) return FMath::Max(Fin.Place, 1); int32 P = 1; for (const FSAFoe& F : Foes) P += F.T > 0 || F.Prog > Prog; return P; }

void USARace::RunTick(float Dt)
{
	FoeTick(Dt);
	ASAGameMode* X = Game(); ASACar* C = X->Car; const FSARoute& R = X->Route; const int32 N = R.Num(); const FVector P = C->GetActorLocation();
	if (Ph == EPhase::Grid) { const int32 B = Clock < -3 ? 4 : FMath::CeilToInt32(-Clock - 1e-6); if (B < Beat) { if (B <= 3 && B > 0) Beep(false); Beat = B; } if (Fx) Fx->Gates(0, Dt); return; }
	if (Ph == EPhase::Done) { if (Fx) Fx->Gates(G.Num(), Dt); if ((DoneT += Dt) > 1.8f && !Page) OpenPage(true); return; }
	const int32 I = R.Nearest(P, ((Prog % N) + N) % N); int32 D = I - ((Prog % N) + N) % N; if (D > N / 2) D -= N; if (D < -N / 2) D += N; Prog += D; const float Hz = float(FMath::Abs(P.Z - R.Pos[I].Z)); const bool bOn = FVector::Dist2D(P, R.Pos[I]) < R.Width[I] / 2 + 900 && Hz < 600; const int32 Gi = G.IsValidIndex(Next) ? G[Next].I : N;
	if (bOn && C->WheelsOnGround() >= 3 && C->GetActorUpVector().Z > .8f && Hz < 200 && FMath::Abs(R.Lateral(I, P)) < R.Width[I] / 2 - 80 && Prog < Gi) Last = Prog;
	// 开过了门却没穿过：提示一次，仍可退回去补，或者按重置回到门前
	if (!bWarn && Prog > Gi + 6) { bWarn = true; Say(FString::Printf(TEXT("漏了检查点  按 %s 回到它前面"), *KeyText(ESAKey::Reset)), Am, 6); }
	const double Vd = C->GetVelocity() | R.Dir(I); WrongT = bOn && Vd < -400 ? WrongT + Dt : 0; OffT = bOn ? 0 : OffT + Dt; if (WrongT > 1.5f && MsgT + 1 < FPlatformTime::Seconds()) Say(TEXT("方向反了"), Am, 1.2f); else if (OffT > 2 && MsgT + 1 < FPlatformTime::Seconds()) Say(FString::Printf(TEXT("偏离赛道  按 %s 回到赛道"), *KeyText(ESAKey::Reset)), Am, 1.2f);
	if (Fx) { Fx->Gates(Next, Dt); FTransform T; float St; const bool b = Rival && FSASettings::Get().bGhost && Rival->At(float(FMath::Max(Clock, 0.)), T, St); Fx->GhostAt(b ? &T : nullptr, P); }
}
/** 重置只修车、放回本局最后驶过的赛道位置，绝不往前送 */
bool USARace::OnReset()
{
	if (!bRacing) return false; ASAGameMode* X = Game(); if (Ph != EPhase::Run || !X || !X->Car) return true; const FSARoute& R = X->Route; const int32 N = R.Num(); const double M = R.Length / N / 100;   // 每点米数
	// 至少退 8 m，车头离开刚撞的东西；上次重置后没开出 40 m 又重置，就一次比一次多退 20 m，不会卡死在同一处
	RstN = Last - RstAt < 40 / M ? RstN + 1 : 0; Last -= FMath::CeilToInt((8 + 20 * RstN) / M); Last = FMath::Max(FMath::Min(Last, (G.IsValidIndex(Next) ? G[Next].I : N) - 4), -4);
	if (!X->Place(((Last % N) + N) % N)) return true; Prog = Last; { int32 D = X->Idx - ((Last % N) + N) % N; if (D > N / 2) D -= N; if (D < -N / 2) D += N; Prog += D; RstAt = Last = Prog; } UE_LOG(LogTemp, Display, TEXT("SA_RACE 重置 路线 %d 进度 %.0f m 连续 %d"), Cur, Prog * M, RstN); bWarn = false; ++Resets0; ++X->Resets; WrongT = OffT = 0; Say(TEXT("已回到赛道，计时继续"), Cy, 1.6f); return true;
}

// ---------------------------------------------------------------- 漫游：起点光圈、发现、存位置

void USARace::Roam(float Dt)
{
	ASAGameMode* X = Game(); ASACar* C = X->Car; const FVector P = C->GetActorLocation(); const bool bOk = !C->bGarage && !Title() && !C->bFrozen; InRing = -1; int32 Lit = -1;
	for (int32 I = 0; I < StartL.Num(); ++I) { const float D = FVector::Dist(StartL[I].P, P); if (D < 30000 && Fx) Fx->Ring(StartL[I].Route, StartL[I]); if (D < 520 && FVector::Dist2D(StartL[I].P, P) < 420) { InRing = StartL[I].Route; Lit = InRing; } }
	if (Fx) Fx->Rings(bOk ? Lit : -2, Dt); const auto* Sr = USAStreet::Of(this); Still = bOk && !(Sr && Sr->Chase != USAStreet::EChase::None) && InRing >= 0 && C->GetVelocity().Size() < 84 && C->WheelsOnGround() >= 3 ? Still + Dt : 0;
	if ((ScanT += Dt) > .5f && bOk) { ScanT = 0; if (const auto* Q = GetWorld()->GetSubsystem<USASpots>()) for (const FSpot& S : Q->List()) if (S.bPresent && FVector::Dist(S.P, P) < 4500 && !FSASave::Get().Found(S.Car)) { FSASave::Get().Find(S.Car); Say(FString::Printf(TEXT("发现停放车辆  %s   %d / %d"), *SARaceShort(S.Car), FSASave::Get().NumFound(), Q->List().Num()), Cy, 4); } }
	Keep(Dt); Tips(Dt);
}
/** 每 2 秒记一次能安全恢复的位置，每 20 秒或退出时写盘 */
void USARace::Keep(float Dt)
{
	ASAGameMode* X = Game(); ASACar* C = X->Car; FSASave& S = FSASave::Get(); if ((LastT += Dt) > 2 && !C->bGarage && C->WheelsOnGround() == 4 && C->GetActorUpVector().Z > .95f && C->GetActorLocation().Z > 100)
	{
		LastT = 0; FSASave::FLast L{ true, C->GetActorLocation(), float(C->GetActorRotation().Yaw), X->TimeMode, CarId() }; if (!S.Last.bSet || FVector::Dist(L.P, S.Last.P) > 200 || L.Time != S.Last.Time || L.Car != S.Last.Car) { S.Last = L; S.bDirty = true; }
	}
	if ((SaveT += Dt) > 20 && S.bDirty) { SaveT = 0; S.Save(); }
}
/** 开局回到上次离开的地方与时段；位置放不下车就用默认起点 */
bool USARace::Resume()
{
	ASAGameMode* X = Game(); const FSASave::FLast L = FSASave::Get().Last; int32 R; if (!X || !L.bSet || FSASave::Off() || FParse::Value(FCommandLine::Get(), TEXT("SARoute="), R)) return false; ASACar* C = X->Car;
	if (L.Time != X->TimeMode && !FParse::Param(FCommandLine::Get(), TEXT("SANight")) && !FParse::Param(FCommandLine::Get(), TEXT("SADusk"))) if (TActorIterator<ASACity> I(GetWorld()); I) { X->TimeMode = L.Time; I->SetTime(ESATime(L.Time)); C->SetLamps(L.Time > 0); X->bNight = L.Time > 0; }
	FTransform T; if (!C->Settle(L.P, L.Yaw, T) || FMath::Abs(T.GetLocation().Z - L.P.Z) > 100) return false; const FSACarSpec& S = C->Vis->Spec(); const FVector M = T.TransformPosition(FVector(0, 0, 85));
	if (GetWorld()->OverlapBlockingTestByChannel(M, T.GetRotation(), ECC_Camera, FCollisionShape::MakeBox(FVector(S.L * 50 + 10, S.W * 50 + 10, 45)), FCollisionQueryParams(NAME_None, false, C))) return false;
	if (TActorIterator<ASACity> I(GetWorld()); I) { TArray<FVector> Q; I->NearCars(M, 700, Q); if (Q.Num()) return false; } bool bFull = false; if (const auto* Q = GetWorld()->GetSubsystem<USASpots>()) for (const FSpot& Y : Q->List()) bFull |= Y.bPresent && FVector::Dist(Y.P, L.P) < 520; if (bFull) return false;
	C->ResetTo(T); X->Idx = X->Safe = X->Route.Nearest(T.GetLocation()); UE_LOG(LogTemp, Display, TEXT("SA_SAVE 回到上次位置 偏差 %.1f cm 时段 %d"), FVector::Dist2D(T.GetLocation(), L.P), L.Time); return true;
}

// ---------------------------------------------------------------- 首次引导：只提示，做到了就消失

void USARace::TipDone(int32 I) { FSASave& S = FSASave::Get(); if (I < 0 || I > 3 || S.Tips >> I & 1) return; S.Tips |= 1u << I; S.bDirty = true; if (Tip == I) { TipOk = FPlatformTime::Seconds(); TipRest = 2.5f; } UE_LOG(LogTemp, Display, TEXT("SA_TIP 完成 %d"), I); }
void USARace::Tips(float Dt)
{
	ASAGameMode* X = Game(); ASACar* C = X->Car; if (Title() || C->bGarage || FSASettings::Get().bMenuOpen) return; const uint32 Had = FSASave::Get().Tips; const auto& M = C->Sim(); const float V = FMath::Abs(C->Kmh()), Deg = float(C->Chassis->Drv.steer) * 57.3f; const auto& Cm = C->Chassis->Cmd;
	if (Tip >= 0 && Had >> Tip & 1) { if ((TipRest -= Dt) <= 0) Tip = -1; return; }
	if (Tip < 0) { if ((TipRest -= Dt) > 0) return; for (int32 I = 0; I < 4 && Tip < 0; ++I) if (!(Had >> I & 1) && !(TipSkip >> I & 1)) Tip = I; if (Tip < 0) return; TipT = 0; TipS = 0; TipN0 = X->Resets; if (const auto* PC = Player(); PC && PC->PlayerCameraManager) TipCam = PC->PlayerCameraManager->GetCameraRotation(); return; }
	if (V > 3 || Tip > 1) TipT += Dt; if (TipT > 75) { TipSkip |= 1 << Tip; Tip = -1; TipRest = 20; return; }   // 一直没做就先不烦人，下次启动再提
	if (Tip == 0) { if (V > 12 && FMath::Abs(Deg) > 5) TipS |= Deg > 0 ? 1 : 2; if (V > 5 && TipS && TipS != 3 && FMath::Abs(Deg) < 1.2f) TipS |= 4; if (TipS == 3 || TipS & 4) TipDone(0); }   // 打过去，又自己打了回来
	else if (Tip == 1) { if (Cm.bHand && !C->bParked && V > 25) TipS = 1; if ((TipS && M.slide > .7 && V > 15) || (M.slide > .95 && V > 25)) TipDone(1); }
	else if (Tip == 2) { if (const auto* PC = Player(); PC && PC->PlayerCameraManager && (C->bLookBack || FMath::Abs(FMath::FindDeltaAngleDegrees(PC->PlayerCameraManager->GetCameraRotation().Yaw, C->GetVelocity().Size2D() > 300 ? C->GetVelocity().Rotation().Yaw : C->GetActorRotation().Yaw)) > 50)) TipS |= 1; if (X->Resets > TipN0) TipS |= 2; if (TipS == 3) TipDone(2); }
	else if (Tip == 3) { const auto* Q = GetWorld()->GetSubsystem<USASpots>(); if (Q && !Q->Prompt().IsEmpty()) TipDone(3); }
}

// ---------------------------------------------------------------- 每帧与按键

void USARace::Tick(float Dt)
{
	Super::Tick(Dt); ASAGameMode* X = Game(); if (!X || !X->Car || !X->bPlaced || !Fx) return; if (!City.IsValid()) if (TActorIterator<ASACity> I(GetWorld()); I) City = *I; Bound = X->Car; Dt = FMath::Min(Dt, .1f);
	if (Title() && Ph != EPhase::Roam) { UE_LOG(LogTemp, Display, TEXT("SA_RACE 返回片头，本局放弃")); Leave(); Veil = 0; }   // 片头自己有黑场
	if (Ph == EPhase::Prep) Prep(Dt); else if (Veil > 0) Veil = FMath::Max(Veil - Dt / .35f, 0.f);
	if (APlayerController* PC = Player(); PC && PC->PlayerCameraManager && (Veil > 0 || bVeil)) { bVeil = Veil > 0; if (bVeil) PC->PlayerCameraManager->SetManualCameraFade(Veil, FLinearColor::Black, false); else PC->PlayerCameraManager->StopCameraFade(); }
	if (!GetWorld()->IsPaused()) { Drain(); if (Ph == EPhase::Roam) Roam(Dt); else if (Ph != EPhase::Prep) { Fx->Rings(-2, Dt); RunTick(Dt); } }
	FSARaceTest::Tick(*this, Dt);
}
bool USARace::OnKey(const FKey& K, bool bRepeat)
{
	if (Page) { if (bRepeat && !Held.Contains(K)) return true; Held.Add(K); const TSharedRef<SSARacePage> P = Page.ToSharedRef(); P->Key(K, bRepeat); return true; }
	if (bRepeat) return Held.Contains(K); Held.Remove(K); const FSASettings& S = FSASettings::Get(); if (S.bMenuOpen || Title() || !Game() || !Game()->Car || Game()->Car->bGarage) return false;
	if ((K == S.K(ESAKey::Race) || K == EKeys::Gamepad_RightShoulder) && Ph == EPhase::Roam && Still > .15f) { Held.Add(K); Begin(InRing); return true; }
	if (Ph == EPhase::Done && (K == S.K(ESAKey::Race) || K == EKeys::Gamepad_RightShoulder || K == EKeys::Escape || K == EKeys::Gamepad_Special_Right)) { Held.Add(K); OpenPage(true); return true; } return false;
}
void USARace::OpenPage(bool bResult)
{
	APlayerController* PC = Player(); UGameViewportClient* V = GetWorld()->GetGameViewport(); if (Page || !PC || !V || !Game() || !Game()->Car || Game()->Car->bGarage || Ph == EPhase::Prep || Title()) return; auto& C = Game()->Car->Chassis->Cmd; C.KeySteer = C.KeyThrottle = C.KeyBrake = C.PadSteer = C.PadThrottle = C.PadBrake = 0; C.Shift = 0; PC->FlushPressedKeys();
	bOldCursor = PC->ShouldShowMouseCursor(); FInputModeGameAndUI Im; Im.SetHideCursorDuringCapture(false); Im.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock); PC->SetInputMode(Im); PC->SetShowMouseCursor(true); if (AHUD* H = PC->GetHUD()) { bOldHud = H->bShowHUD; H->bShowHUD = false; }
	PC->SetPause(true); FSASettings::Get().bMenuOpen = true; Page = SNew(SSARacePage, this, bResult ? SSARacePage::Result : bRacing ? SSARacePage::Pause : SSARacePage::Pick); V->AddViewportWidgetContent(Page.ToSharedRef(), 95);
}
void USARace::ClosePage()
{
	if (!Page) return; if (UGameViewportClient* V = GetWorld()->GetGameViewport()) V->RemoveViewportWidgetContent(Page.ToSharedRef()); Page.Reset(); FSASettings::Get().bMenuOpen = false;
	if (APlayerController* PC = Player()) { PC->SetPause(false); PC->SetInputMode(FInputModeGameOnly()); PC->SetShowMouseCursor(bOldCursor); if (AHUD* H = PC->GetHUD()) H->bShowHUD = bOldHud; }
}
/** 倒数短音与出发长音：两个泛音的钟形音，现场合成 */
void USARace::Beep(bool bGo)
{
	const FSASettings& S = FSASettings::Get(); const float Vol = S.VolMaster * S.VolSfx * .5f; if (Vol <= 0 || !FApp::CanEverRenderAudio() || FParse::Param(FCommandLine::Get(), TEXT("SAMute"))) return; const int32 Sr = 48000, N = int32(Sr * (bGo ? .75f : .22f)); TArray<int16> B; B.SetNum(N); const float F = bGo ? 1318.5f : 659.3f;
	for (int32 I = 0; I < N; ++I) { const float T = float(I) / Sr, E = FMath::Min(T / .004f, 1.f) * FMath::Exp(-T * (bGo ? 4.5f : 14.f)) * FMath::Min(float(N - I) / 400, 1.f); B[I] = int16(26000 * E * (.72f * FMath::Sin(2 * PI * F * T) + .2f * FMath::Sin(4 * PI * F * T) + .08f * FMath::Sin(6 * PI * F * T))); }
	Snd = NewObject<USoundWaveProcedural>(this); Snd->SetSampleRate(Sr); Snd->NumChannels = 1; Snd->Duration = float(N) / Sr; Snd->bLooping = false; Snd->QueueAudio(reinterpret_cast<const uint8*>(B.GetData()), N * 2); UGameplayStatics::PlaySound2D(this, Snd, Vol);
}
FString USARace::Status() const
{
	if (Ph == EPhase::Roam || Ph == EPhase::Prep || !G.Num()) return FString::Printf(TEXT("漫游   当前赛事 %s"), FSARouteInfo::Of(Sel).Name); return FString::Printf(TEXT("%s   %s   检查点 %d / %d"), FSARouteInfo::Of(Cur).Name, *Clk(Time()), FMath::Min(Next + 1, G.Num()), G.Num());
}

// ---------------------------------------------------------------- 画面上的字

void USARace::Hud(UCanvas* Cv, UFont* F, float U)
{
	if (Title()) return; const FSASettings& S = FSASettings::Get(); const float W = Cv->SizeX, H = Cv->SizeY; const double Now = FPlatformTime::Seconds();
	auto Box = [&](float X, float Y, float Bw, float Bh, FLinearColor C) { FCanvasTileItem T(FVector2D(X, Y), GWhiteTexture, FVector2D(Bw, Bh), C); T.BlendMode = SE_BLEND_Translucent; Cv->DrawItem(T); };
	auto Wide = [&](const FString& X, float Sz) { float A = 0; for (const TCHAR C : X) A += C > 0x2e80 ? 1.34f : C == ' ' ? .33f : .72f; return A * Sz * U; };
	auto Txt = [&](const FString& X, float Px, float Py, float Sz, FLinearColor C, bool bMid = false) { if (S.bContrast && !X.IsEmpty() && C.A > .3f) { const float Bw = Wide(X, Sz) + 12 * U; Box(bMid ? Px - Bw / 2 : Px - 6 * U, Py - U, Bw, Sz * 1.34f * U + 2 * U, FLinearColor(0, 0, 0, .82f * C.A)); } FCanvasTextItem T(FVector2D(Px, Py), FText::FromString(X), FSlateFontInfo(F, FMath::Max(FMath::RoundToInt(Sz * U), 6), TEXT("Bold")), C); T.bCentreX = bMid; T.EnableShadow(FLinearColor(0, 0, 0, .8f * C.A)); Cv->DrawItem(T); };
	auto Bar = [&](const FString& X, float Y, float Sz, FLinearColor C, float A = 1) { const float Bw = Wide(X, Sz) + 48 * U; Box((W - Bw) / 2, Y - 8 * U, Bw, Sz * 1.34f * U + 18 * U, FLinearColor(0, 0, 0, .5f * A)); Txt(X, W / 2, Y, Sz, C.CopyWithNewOpacity(A), true); };
	if (Ph == EPhase::Prep) { if (Step > 0) { Txt(FSARouteInfo::Of(Ask).Name, W / 2, H * .43f, 44, Wh, true); Txt(bAskRace ? TEXT("就位中") : TEXT("前往起点"), W / 2, H * .52f, 18, Cy, true); } return; }
	if (Now - MsgT < MsgL) Bar(Msg, H * .24f, 24, MsgC, FMath::Clamp(float(MsgL - (Now - MsgT)) * 3, 0.f, 1.f));
	if (Ph == EPhase::Roam)
	{
		if (Still > .15f) { const FSARoute* R = Data(InRing); const float* T = Target(InRing, ClassOf(CarId())); Bar(FString::Printf(TEXT("按 %s 开始  %s"), *KeyText(ESAKey::Race), *(FSARouteInfo::Of(InRing).Name + FString(Mode ? TEXT("  ") : TEXT("")) + (Mode ? ModeName(Mode) : TEXT("")))), H * .47f, 28, Wh); if (R && T && Mode == 0) Txt(FString::Printf(TEXT("%.1f km   金 %s   银 %s   铜 %s"), R->Length / 1e5f, *Clk(T[0]), *Clk(T[1]), *Clk(T[2])), W / 2, H * .47f + 58 * U, 17, Cy, true); }
		if (Tip >= 0 && S.bHud)
		{
			const bool bDone = FSASave::Get().Tips >> Tip & 1; static const TCHAR* Nm[] = { TEXT("方向盘"), TEXT("手刹与漂移"), TEXT("看四周与重置"), TEXT("地图与换车") }; FString L[2]; const FString Mk = MapKey<ESAKey>();
			if (Tip == 0) { L[0] = FString::Printf(TEXT("按 %s / %s 打方向。松开立即归零，点按可以微调。"), *KeyText(ESAKey::Left), *KeyText(ESAKey::Right)); L[1] = TEXT("车速越高，能打的角度越小。"); }
			if (Tip == 1) { L[0] = FString::Printf(TEXT("入弯时短拉手刹（%s），让车尾滑出去。"), *KeyText(ESAKey::Hand)); L[1] = TEXT("再向滑的方向反打，用点油门稳住。"); }
			if (Tip == 2) { L[0] = FString::Printf(TEXT("%s 按 %s 看车后%s"), TipS & 1 ? TEXT("✓") : TEXT("·"), *KeyText(ESAKey::LookBack), ViewHint()); L[1] = FString::Printf(TEXT("%s 卡住或撞坏了，按 %s 修好并放回路上"), TipS & 2 ? TEXT("✓") : TEXT("·"), *KeyText(ESAKey::Reset)); }
			if (Tip == 3) { L[0] = Mk.IsEmpty() ? FString(TEXT("城里停着 15 辆不同的车，找到 P 牌车位就能看到。")) : FString::Printf(TEXT("按 %s 打开地图，P 点停着不同的车，可以设为目的地。"), *Mk); L[1] = FString::Printf(TEXT("停稳靠近，按 %s 换乘。赛事在 Esc 菜单里选。"), *KeyText(ESAKey::Swap)); }
			const float X = 40 * U, Y = 40 * U, Bw = FMath::Max3(Wide(L[0], 17), Wide(L[1], 17), 320 * U) + 44 * U; Box(X, Y, Bw, 128 * U, FLinearColor(.004f, .006f, .012f, .62f)); Box(X, Y, 4 * U, 128 * U, bDone ? Gd : Mg); Txt(FString::Printf(TEXT("%d/4  %s%s"), Tip + 1, Nm[Tip], bDone ? TEXT("   ✓ 学会了") : TEXT("")), X + 20 * U, Y + 12 * U, 18, bDone ? Gd : Cy); for (int32 I = 0; I < 2; ++I) Txt(L[I], X + 20 * U, Y + (50 + I * 36) * U, 17, bDone ? Gr : Wh);
		}
		return;
	}
	// 比赛：左上角用时与分段，中间倒数与差值
	const float X = 40 * U, Y = 32 * U; const float* T = Target(Cur, ClassOf(Fin.Car)); if (S.bHud || Ph == EPhase::Done)
	{
		Txt(FSARouteInfo::Of(Cur).Name, X, Y, 22, Cy); Txt(Clk(Time()), X, Y + 34 * U, 46, Wh); float Y1 = Y + 104 * U; const float Pg = float(Next) / FMath::Max(G.Num(), 1); Box(X, Y1, 300 * U, 5 * U, FLinearColor(1, 1, 1, .22f)); Box(X, Y1, 300 * U * Pg, 5 * U, Am); for (int32 K : { SecG[0], SecG[1] }) Box(X + 300 * U * (K + 1) / G.Num() - U, Y1 - 4 * U, 2 * U, 13 * U, Wh); Y1 += 16 * U;
		Txt(FString::Printf(TEXT("检查点 %d / %d"), FMath::Min(Next + 1, G.Num()), G.Num()), X, Y1, 17, Wh); Y1 += 30 * U; if (Mode == 1)
		{
			Txt(FString::Printf(TEXT("第 %d / %d"), Place(), Foes.Num() + 1), X, Y1, 34, Am); Y1 += 54 * U; const double Mt = Game()->Route.Length / FMath::Max(Game()->Route.Num(), 1) / 100; TArray<const FSAFoe*> Q; for (const FSAFoe& Fo : Foes) Q.Add(&Fo); Q.Sort([](const FSAFoe& A, const FSAFoe& B) { return A.T > 0 && B.T > 0 ? A.T < B.T : A.Prog > B.Prog; });
			for (const FSAFoe* Fo : Q) { const int32 Gp = FMath::RoundToInt((Fo->Prog - Prog) * Mt); Txt(Fo->Name + TEXT("  ") + SACarTag(Fo->Id) + (Fo->T > 0 ? TEXT("  ") + Clk(Fo->T) : FString::Printf(TEXT("  %s %d m"), Gp >= 0 ? TEXT("前") : TEXT("后"), FMath::Abs(Gp))), X, Y1, 15, Gp >= 0 ? Wh : Gr); Y1 += 26 * U; } if (bCup) Txt(FString::Printf(TEXT("锦标赛 第 %d / %d 站   积分 %d"), CupI + 1, FSARouteInfo::All().Num(), CupPt[0]), X, Y1 + 4 * U, 15, Cy);
		}
		else if (Mode == 2) { const auto* Q = USAStreet::Of(this); const float Dr = Ph == EPhase::Done ? Fin.Drift : Q ? Q->Drift.Total : 0; Txt(FString::Printf(TEXT("%.0f 分"), Dr), X, Y1, 34, Mg); Y1 += 54 * U; const int32 M = Dr >= DriftGoal(Cur, 0) ? 3 : Dr >= DriftGoal(Cur, 1) ? 0 : Dr >= DriftGoal(Cur, 2) ? 1 : 2; if (M < 3) Txt(FString::Printf(TEXT("%s %.0f 分"), M == 0 ? TEXT("金牌") : M == 1 ? TEXT("银牌") : TEXT("铜牌"), DriftGoal(Cur, M)), X, Y1, 17, Gr); }
		if (Fin.Old.T > 0) { Txt(TEXT("最佳 ") + Clk(Fin.Old.T), X, Y1, 17, Gr); Y1 += 28 * U; }
		if (T && Mode == 0) { const double Tn = Time(); const int32 M = Tn <= T[0] ? 0 : Tn <= T[1] ? 1 : Tn <= T[2] ? 2 : 3; static const TCHAR* Mn[] = { TEXT("金牌"), TEXT("银牌"), TEXT("铜牌") }; static const FLinearColor Mc[] = { FLinearColor(1, .72f, .15f), FLinearColor(.78f, .84f, .9f), FLinearColor(.9f, .48f, .22f) }; if (M < 3) Txt(FString::Printf(TEXT("%s %s"), Mn[M], *Clk(T[M])), X, Y1, 17, Mc[M]); }
	}
	if (Ph == EPhase::Grid) { const int32 B = Clock < -3 ? 4 : FMath::Clamp(FMath::CeilToInt32(-Clock - 1e-6), 1, 3); const float Fr = float(FMath::Frac(-Clock)); if (B > 3) Bar(TEXT("准备"), H * .30f, 40, Cy); else Txt(FString::FromInt(B), W / 2, H * .24f, 110 + 26 * Fr, FMath::Lerp(Wh, Am, 1 - Fr), true); }
	else if (Ph == EPhase::Run && Clock < 1) Txt(TEXT("出发"), W / 2, H * .25f, 84, Gd.CopyWithNewOpacity(float(1 - Clock)), true);
	else if (Ph == EPhase::Done) { Bar(!Fin.bValid || Mode == 0 ? Clk(Fin.T) : Mode == 1 ? FString::Printf(TEXT("第 %d 名"), Fin.Place) : FString::Printf(TEXT("%.0f 分"), Fin.Drift), H * .30f, 54, Wh); Txt(Fin.bValid ? TEXT("冲线") : TEXT("漏了检查点，不计成绩"), W / 2, H * .30f + 92 * U, 22, Fin.bValid ? Cy : Am, true); }
	if (Ph != EPhase::Grid && Now - SplitT < 3.5) Bar(Split, H * .16f, 26, bSplitUp ? FLinearColor(.35f, .75f, 1) : FLinearColor(1, .6f, .05f), FMath::Clamp(float(3.5 - (Now - SplitT)) * 3, 0.f, 1.f));
	if (Ph == EPhase::Run && Fx && Fx->GhostShown() && Clock < 6) Bar(TEXT("幽灵车  ") + SARaceShort(Rival->Car) + TEXT("  ") + Clk(Rival->Time), H * .15f, 16, Cy);
}
const TCHAR* USARace::ViewHint() { const auto F = []<class T>(const T&) -> const TCHAR* { if constexpr (requires(T X) { X.bMouseView; }) return TEXT("，方向键或触控板转视角"); else return TEXT(""); }; return F(FSASettings::Get()); }
