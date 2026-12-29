// 比赛层走查：-SARaceTest=flow（五条路线全流程）| cal（标定，配 -SACalRoutes= -SACalCars=）| save（存档）| shots（截图）
#include "SARace.h"
#include "SACar.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SAMap.h"
#include "SAMenu.h"
#include "SARacePage.h"
#include "SASettings.h"
#include "SASpots.h"
#include "SAStreet.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"
#include "PhysicsEngine/BodySetup.h"

namespace
{
	int32 Bad = 0, Num = 0; float Stuck = 0; void Ck(const FString& N, bool b) { ++Num; Bad += !b; UE_LOG(LogTemp, Display, TEXT("SA_RACE_T %s %s"), b ? TEXT("通过") : TEXT("失败"), *N); }
	void Done() { UE_LOG(LogTemp, Display, TEXT("SA_RACE_T 结束 共 %d 项 失败 %d"), Num, Bad); FPlatformMisc::RequestExit(false); }
}
void FSARaceTest::Tick(USARace& R, float Dt)
{
	static FString Mode; static int32 On = -1; if (On < 0) { On = FCString::Stristr(FCommandLine::Get(), TEXT("-SARaceTest")) != nullptr; if (On && !FParse::Value(FCommandLine::Get(), TEXT("SARaceTest="), Mode)) Mode = TEXT("flow"); } if (!On) return;
	ASAGameMode* X = R.Game(); ASACar* C = X->Car; const double Now = FPlatformTime::Seconds(), W = R.GetWorld()->GetTimeSeconds(); static int32 St = 0, Ri = 0; static double T = 0, Rt0 = 0; const auto& All = FSARouteInfo::All(); auto Go = [&](int32 S) { St = S; T = W; Rt0 = Now; }; if (W < 3) return; auto Key = [&](const FKey& K) { R.OnKey(K, false); R.OnKeyUp(K); };
	auto Snap = [&](const FString& N) { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/race_%s.png"), *N), true, false); UE_LOG(LogTemp, Display, TEXT("SA_RACE_T 截图 %s"), *N); };
	auto Drive = [&] { C->bAutoKeys = true; if (R.Ph == USARace::EPhase::Run || R.Ph == USARace::EPhase::Done) { X->Drive(Dt); static bool bHill = FParse::Param(FCommandLine::Get(), TEXT("SAHill")); static float Slow = 0; static double Was = 0; static bool bFloor = false;   // 起步：坡上 1 s 还没动就踩到底，到 25 km/h 再松，和人一样（驾驶员的油门按满增压算，涡轮车在坡上会给少）。-SAHill：开头 4 s 一直按住油门，量各车坡起
			Slow = R.Ph == USARace::EPhase::Run && C->Kmh() < 6 && R.Clock > .1 ? Slow + Dt : 0; bFloor = R.Ph == USARace::EPhase::Run && C->Kmh() < 25 && (bFloor || Slow > 1); if (bFloor || (bHill && R.Clock < 4)) { C->KeyThrottle = 1; C->KeyBrake = 0; } if (bHill && Was < 4 && R.Clock >= 4 && R.Clock < 5) UE_LOG(LogTemp, Display, TEXT("SA_HILL %s 按住油门 4 s 车速 %.1f km/h 坡 %.1f° 重置 %d"), *C->Vis->Spec().Id, C->Kmh(), C->GetActorRotation().Pitch, X->Resets); Was = R.Clock; if (C->Kmh() < 3 && R.Ph == USARace::EPhase::Run && R.Clock > 5) { if ((Stuck += Dt) > 4) { Stuck = 0; const FVector P = C->GetActorLocation(); UE_LOG(LogTemp, Display, TEXT("SA_RACE_T 驾驶员卡住 %s 配速 %.2f 里程 %.0f m 横 %.1f m 半宽 %.1f 车头偏 %.0f° 位置 %.1f %.1f %.1f"), *C->Vis->Spec().Id, X->Pace, X->Route.S[X->Idx] / 100, X->Route.Lateral(X->Idx, P) / 100, X->Route.Width[X->Idx] / 200, FRotator::NormalizeAxis(C->GetActorRotation().Yaw - X->Route.Dir(X->Idx).Rotation().Yaw), P.X / 100, -P.Y / 100, P.Z / 100);
		{ const auto& M = C->Sim(); FString Wf; for (const auto& Wh : M.w) Wf += FString::Printf(TEXT(" [%d 载 %.0f 纵 %.0f 转 %.1f 滑 %.2f]"), Wh.contact, Wh.fz, Wh.fx, Wh.omega, Wh.kappa); UE_LOG(LogTemp, Display, TEXT("SA_RACE_T   车况 挡 %d 转速 %.0f 离合 %.2f 节气门 %.2f 油门 %.2f 刹车 %.2f 手刹 %d 驻车 %d 换挡 %.2f 坡 %.1f° 速度 %.2f km/h%s"), M.gear, M.rpm(), M.clutch, M.load, C->Chassis->Drv.throttle, C->Chassis->Drv.brake, C->Chassis->Cmd.bHand, C->bParked, M.shiftT, C->GetActorRotation().Pitch, C->Kmh(), *Wf); }
		{ const FVector F = C->GetActorForwardVector(), S = C->GetActorRightVector(); FHitResult H; FCollisionQueryParams Pm(NAME_None, false, C); for (float Z : { 20.f, 45.f, 80.f }) for (float Y : { -80.f, 0.f, 80.f }) { const FVector A = P + S * Y + C->GetActorUpVector() * Z; if (R.GetWorld()->LineTraceSingleByChannel(H, A, A + F * 700, ECC_Visibility, Pm)) UE_LOG(LogTemp, Display, TEXT("SA_RACE_T   前方 高 %.0f 横 %.0f 距 %.1f m %s %s 法 %.2f %.2f %.2f"), Z, Y, H.Distance / 100, *GetNameSafe(H.GetActor()), *GetNameSafe(H.GetComponent() && H.GetComponent()->IsA<UStaticMeshComponent>() ? Cast<UStaticMeshComponent>(H.GetComponent())->GetStaticMesh() : nullptr), H.ImpactNormal.X, H.ImpactNormal.Y, H.ImpactNormal.Z); } } X->ResetCar(); } } else Stuck = 0; } else { C->KeySteer = C->KeyThrottle = C->KeyBrake = 0; } };
	auto Stop = [&] { C->KeySteer = C->KeyThrottle = C->KeyBrake = 0; }; X->Pace = X->Pace > 0 ? X->Pace : .85f;

	if (Mode == TEXT("save"))
	{
		FSASave A; IFileManager& F = IFileManager::Get(); const FString D = FSASave::Dir(), P = D / TEXT("progress.sav"); if (FSASave::Off()) { Ck(TEXT("要用 -SASave= 指定测试目录"), false); Done(); On = 0; return; } F.DeleteDirectory(*D, false, true);
		FSABest B; B.T = 101.2345f; B.Sec[0] = 30.5f; B.Sec[1] = 66.25f; B.Sec[2] = B.T; B.Medal = 2; Ck(TEXT("首次成绩算新纪录"), A.Record(3, TEXT("ae86"), B)); A.Find(TEXT("f40")); A.Last = { true, FVector(100, -200, 2300), 45.5f, 2, TEXT("ae86") }; A.Route = 9; A.Tips = 5; Ck(TEXT("写入"), A.Save());
		B.T = 99; B.Sec[2] = 99; B.Medal = 1; Ck(TEXT("更快算新纪录"), A.Record(3, TEXT("ae86"), B)); FSABest Sl = B; Sl.T = 120; Ck(TEXT("更慢不算"), !A.Record(3, TEXT("ae86"), Sl)); A.Save(); auto Same = [](const FSASave& S, float Tm) { const FSABest* Q = S.Best(3, TEXT("ae86")); return Q && FMath::IsNearlyEqual(Q->T, Tm, 1e-3f) && FMath::IsNearlyEqual(Q->Sec[0], 30.5f, 1e-3f) && Q->Medal == 2 && S.Found(TEXT("f40")) && S.Last.bSet && S.Last.P.Equals(FVector(100, -200, 2300), .1) && S.Last.Time == 2 && S.Last.Car == TEXT("ae86") && S.Route == 9 && S.Tips == 5; };
		{ FSASave S; S.Load(); Ck(TEXT("读回一致，奖牌只升不降"), Same(S, 99)); Ck(TEXT("没有残留临时文件"), !F.FileExists(*(P + TEXT(".tmp")))); }
		FString Good; FFileHelper::LoadFileToString(Good, *P); auto Put = [&](const FString& Fl, const FString& Tx) { FFileHelper::SaveStringToFile(Tx, *Fl, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM); };
		struct FCase { const TCHAR* N; FString T; }; for (const FCase& Q : { FCase{ TEXT("截断一半"), Good.Left(Good.Len() / 2) }, FCase{ TEXT("改了一个数字"), Good.Replace(TEXT("99.0"), TEXT("09.0")) }, FCase{ TEXT("空文件"), FString() }, FCase{ TEXT("乱码"), TEXT("\x01\x02 garbage 1 2 3") } }) { Put(P, Q.T); FSASave S; S.Load(); Ck(FString::Printf(TEXT("主文件%s：用备份恢复（%s）"), Q.N, *S.State), Same(S, 101.2345f) && F.FileExists(*(P + TEXT(".bad")))); }
		{ FSASave S; S.Load(); S.Save(); FSASave Y; Y.Load(); Ck(TEXT("恢复后重新保存，主文件又完好"), Same(Y, 101.2345f) && Y.State == TEXT("正常")); Put(P, TEXT("x")); FSASave Z; Z.Load(); Ck(TEXT("坏文件没有盖掉好备份"), Same(Z, 101.2345f)); }
		F.Delete(*P); { FSASave S; S.Load(); Ck(TEXT("换名途中断电（主文件缺失）：用备份"), Same(S, 101.2345f)); } Put(P, TEXT("x")); Put(P + TEXT(".bak"), TEXT("y")); { FSASave S; S.Load(); Ck(TEXT("都坏了：从头开始不崩（") + S.State + TEXT("）"), !S.Best(3, TEXT("ae86")) && S.Tips == 0); }
		FSAGhost H; H.Car = TEXT("f40"); H.Time = 419.9f; H.Kit = { 1, 2, 3, 0, 0, 0, 0, 0 }; for (int32 I = 0; I < 4200; ++I) H.K.Add({ FVector(I * 330., FMath::Sin(I * .05) * 4000, 2300 + I % 90), FRotator(2, I * .7, -3), .2f }); H.K[2000].P += FVector(60000, 0, 0); TArray<uint8> Bt; H.Pack(Bt); FSAGhost Q; const bool bU = Q.Unpack(Bt); double E = 0, Ea = 0; if (bU) for (int32 I = 0; I < H.K.Num(); ++I) { E = FMath::Max(E, FVector::Dist(H.K[I].P, Q.K[I].P)); Ea = FMath::Max(Ea, double((H.K[I].R - Q.K[I].R).GetNormalized().GetManhattanDistance(FRotator::ZeroRotator))); }
		Ck(FString::Printf(TEXT("幽灵车 7 分钟 %d 字节 ≤ 100 KB，位置误差 %.2f cm 角误差 %.3f°"), Bt.Num(), E, Ea), bU && Bt.Num() <= FSAGhost::MaxBytes && E < 1 && Ea < .05); Bt[500] ^= 8; Ck(TEXT("幽灵车损坏能识别"), !Q.Unpack(Bt)); Bt.SetNum(100); Ck(TEXT("幽灵车截断能识别"), !Q.Unpack(Bt)); Done(); On = 0; return;
	}
	if (Mode == TEXT("cal"))
	{
		static TArray<FString> Rs, Cs, Ps; static int32 I = 0; if (!Rs.Num()) { auto Ls = [](const TCHAR* K, FString S, TArray<FString>& A) { FParse::Value(FCommandLine::Get(), K, S, false); S.ParseIntoArray(A, TEXT(",")); }; Ls(TEXT("SACalRoutes="), TEXT("1,3,7,9,10"), Rs); Ls(TEXT("SACalCars="), TEXT("e46gtr"), Cs); Ls(TEXT("SACalPace="), TEXT("0.85"), Ps); }
		const int32 Nc = Cs.Num(), Np = Ps.Num(); if (I >= Rs.Num() * Nc * Np) { Done(); On = 0; return; } const FString& Rn = Rs[I / (Nc * Np)], &Cn = Cs[I / Np % Nc];
		if (St == 0) { R.Leave(); X->Pace = FCString::Atof(*Ps[I % Np]); C->SetModel(FSACarSpec::Find(Cn)); R.Begin(FCString::Atoi(*Rn)); Go(1); return; }
		Drive(); if (const bool bEnd = R.Ph == USARace::EPhase::Done; bEnd || (R.Ph == USARace::EPhase::Run && (R.Clock > 420 || R.Resets0 > 4))) { const auto& Q = R.Result(); UE_LOG(LogTemp, Display, TEXT("SA_CAL %s %s %.2f %.4f %.3f %.3f %d %d"), *Cn, *Rn, X->Pace, bEnd ? Q.T : 0.f, Q.Sec[0], Q.Sec[1], Q.Missed, R.Resets0); ++I; St = 0; } return;
	}
	if (Mode == TEXT("foe"))   // 对手赛：-SACalRoutes=路线；测试驾驶员开玩家车，看对手起步、名次、重置与结算
	{
		static int32 Rid = 3; static int32 Gm = 1; static float Gap = 0; if (St == 0) { FParse::Value(FCommandLine::Get(), TEXT("SACalRoutes="), Rid); FParse::Value(FCommandLine::Get(), TEXT("SAGameKind="), Gm); R.BeginAs(Gm, Rid); Go(1); return; }
		if (St == 1) { if (R.Ph != USARace::EPhase::Grid) { if (W - T > 30) { Ck(TEXT("就位超时"), false); Done(); On = 0; } return; } if (R.Clock < -.3) return; if (Gm == 1) { Ck(FString::Printf(TEXT("对手 %d 辆"), R.Foes.Num()), R.Foes.Num() == 3); float Mv = 0, Mg = 1e9f; for (const FSAFoe& A : R.Foes) { if (!A.Car.IsValid()) continue; Mv = FMath::Max(Mv, float(A.Car->GetVelocity().Size())); Mg = FMath::Min(Mg, float(FVector::Dist(A.Car->GetActorLocation(), C->GetActorLocation()))); for (const FSAFoe& B : R.Foes) if (&A != &B && B.Car.IsValid()) Mg = FMath::Min(Mg, float(FVector::Dist(A.Car->GetActorLocation(), B.Car->GetActorLocation()))); } Ck(FString::Printf(TEXT("倒数时对手不动 %.1f cm/s，车距最小 %.1f m"), Mv, Mg / 100), Mv < 12 && Mg > 480); Ck(FString::Printf(TEXT("起步时玩家第 %d"), R.Place()), R.Place() == 4); } Go(2); return; }
		if (static const bool bF = FParse::Param(FCommandLine::Get(), TEXT("SAFoeFps")); bF && R.Ph == USARace::EPhase::Run)   // 渲染实时跑：出发 4 秒后量 35 秒帧时间
		{ static TArray<float> A; if (R.Clock > 4) A.Add(FApp::GetDeltaTime() * 1000); if (R.Clock > 39) { A.Sort(); double S = 0; for (float V : A) S += V; const int32 N = A.Num(); int32 Lg = 0; for (float V : A) Lg += V > 60; UE_LOG(LogTemp, Display, TEXT("SA_FPS 对手 %d 雨 %.1f 帧数 %d 平均 %.1f 中位 %.1f P95 %.1f P99 %.1f 最大 %.1f 长帧 %d"), R.Foes.Num(), R.City.IsValid() ? R.City->Rain : 0.f, N, S / N, A[N / 2], A[N * 95 / 100], A[N * 99 / 100], A.Last(), Lg); FPlatformMisc::RequestExit(false); On = 0; return; } }
		if (static const bool bS = FParse::Param(FCommandLine::Get(), TEXT("SAStepMs")); bS && R.Ph == USARace::EPhase::Run)   // 帧的真实耗时与车距的关系
		{ static double P0 = 0; static TMap<int32, FVector2D> H; const double Ms = (Now - P0) * 1000; P0 = Now; float D = 1e9f; TArray<ASACar*> A{ C }; for (const FSAFoe& F : R.Foes) if (F.Car.IsValid()) A.Add(F.Car.Get()); for (int32 I = 0; I < A.Num(); ++I) for (int32 J = I + 1; J < A.Num(); ++J) D = FMath::Min(D, float(FVector::Dist(A[I]->GetActorLocation(), A[J]->GetActorLocation())) / 100); const int32 K = FMath::Min(int32(D), 15); if (R.Clock > .5) { auto& Q = H.FindOrAdd(K); Q.X += Ms; Q.Y += 1; if (Ms > 25) UE_LOG(LogTemp, Display, TEXT("SA_STEP %.0f ms 最近 %.1f m 时刻 %.1f"), Ms, D, R.Clock); } if (R.Clock > 45) { H.KeySort(TLess<int32>()); for (auto& [Kk, Q] : H) UE_LOG(LogTemp, Display, TEXT("SA_STEP 车距 %d m 平均 %.2f ms 帧 %.0f"), Kk, Q.X / Q.Y, Q.Y); for (ASACar* X1 : A) UE_LOG(LogTemp, Display, TEXT("SA_STEP %s 凸包 %d"), *X1->Chassis->CarId, X1->Chassis->GetBodySetup()->AggGeom.ConvexElems.Num()); Done(); On = 0; return; } }
		Drive(); if (R.Ph != USARace::EPhase::Done) { static int32 Q = 0; if (int32(R.Clock / 20) > Q) { Q = int32(R.Clock / 20); FString S; const double M = X->Route.Length / X->Route.Num() / 100; for (const FSAFoe& A : R.Foes) S += FString::Printf(TEXT("  %s %.0f m %.0f km/h 横 %.1f 撞 %d/%d 重置 %d"), *A.Id, A.Prog * M, A.Car.IsValid() ? A.Car->Kmh() : 0.f, A.Car.IsValid() ? X->Route.Lateral(X->Route.Nearest(A.Car->GetActorLocation()), A.Car->GetActorLocation()) / 100 : 0.f, A.Car.IsValid() ? A.Car->WallHits : 0, A.Car.IsValid() ? A.Car->CarHits : 0, A.Resets); UE_LOG(LogTemp, Display, TEXT("SA_RACE_T %.0f s 玩家 %.0f m 第 %d%s"), R.Clock, R.Prog * M, R.Place(), *S); } if (R.Clock > 420) { Ck(TEXT("跑不完"), false); Done(); On = 0; } return; }
		{ const auto& Q = R.Result(); if (Gm == 1) { Ck(FString::Printf(TEXT("结算 %d 行，名次 %d"), Q.Rank.Num(), Q.Place), Q.Rank.Num() == 4 && Q.Place >= 1 && Q.Place <= 4 && FSASave::Get().Mark(TEXT("foe:") + FString::FromInt(Rid)) == 5 - Q.Place); int32 Rs = 0; for (const FSAFoe& A : R.Foes) Rs += A.Resets; Ck(FString::Printf(TEXT("对手重置合计 %d"), Rs), Rs <= 2); } else Ck(FString::Printf(TEXT("漂移赛 %.0f 分，记录 %.0f"), Q.Drift, FSASave::Get().Mark(TEXT("drift:") + FString::FromInt(Rid))), Q.Drift >= 0); Ck(TEXT("计时赛成绩没有被写入"), !FSASave::Get().Best(Rid, R.CarId())); R.Leave(); int32 N = 0; for (TActorIterator<ASACar> I(R.GetWorld()); I; ++I) N += I->bNpc && !I->IsActorBeingDestroyed(); Ck(TEXT("离开后对手车都清掉"), N == 0 && !R.Foes.Num()); Done(); On = 0; } return;
	}
	if (Mode == TEXT("cup"))   // 锦标赛：每站开出 3 秒后直接判完赛，看积分、换站与总分
	{
		if (St == 0) { R.BeginAs(3, 0); Go(1); return; } if (R.Ph != USARace::EPhase::Run || R.Clock < 3) { if (W - T > 40) { Ck(TEXT("某一站没开起来"), false); Done(); On = 0; } return; } R.Foes[R.CupI % 3].T = 50; R.Miss = 0; R.Finish(100 + R.CupI); const auto& Q = R.Result(); Ck(FString::Printf(TEXT("第 %d 站 %s 名次 %d 积分 %d/%d/%d/%d"), R.CupI + 1, FSARouteInfo::Of(R.Cur).Name, Q.Place, R.CupPt[0], R.CupPt[1], R.CupPt[2], R.CupPt[3]), Q.Place == 2 && R.CupPt[0] == 6 * (R.CupI + 1) && R.CupPt[0] + R.CupPt[1] + R.CupPt[2] + R.CupPt[3] == 23 * (R.CupI + 1) && R.Cur == All[R.CupI].Id);
		if (R.CupI == 4) { Ck(FString::Printf(TEXT("总名次写入存档 %.0f"), FSASave::Get().Mark(TEXT("cup"))), FSASave::Get().Mark(TEXT("cup")) > 0); R.Leave(); Ck(TEXT("离开后回到计时赛"), R.Mode == 0 && !R.bCup); Done(); On = 0; return; } R.CupNext(); Go(1); return;
	}
	if (Mode == TEXT("menu"))   // 赛事页与暂停菜单、大地图、车库、比赛互相切换。真实按键通道；不要带 -unattended，否则没有菜单
	{
		auto* Mn = R.GetWorld()->GetSubsystem<USAMenu>(); auto* Mp = R.GetWorld()->GetSubsystem<USAMap>(); auto Tap = [&](const FKey& K, int32 N = 1) { FSlateApplication& A = FSlateApplication::Get(); while (N-- > 0) { const FKeyEvent E(K, FModifierKeysState(), 0, false, 0, 0); A.ProcessKeyDownEvent(E); A.ProcessKeyUpEvent(E); } };
		static double Nx = 0; auto Wait = [&](double S) { ++St; Nx = Now + S; }; const bool bStop = R.GetWorld()->IsPaused(); if (Now < Nx) return; if (!Mn || !Mp) { Ck(TEXT("菜单与地图都已创建"), false); Done(); On = 0; return; } auto Row = [&](const TCHAR* N) { Tap(EKeys::Down, USAMenu::RowOf(N)); Tap(EKeys::Enter); };
		switch (St)
		{
		case 0: FSlateApplication::Get().SetAllUserFocusToGameViewport(); Wait(6); return;
		case 1: Tap(EKeys::Escape); Ck(TEXT("Esc 打开菜单"), Mn->IsOpen() && bStop == false); Wait(.5); return;
		case 2: Row(TEXT("赛事")); Ck(TEXT("菜单进赛事页"), !Mn->IsOpen() && R.PageOpen() && R.Page->Page == SSARacePage::Pick); Wait(.5); return;
		case 3: Tap(FSASettings::Get().K(ESAKey::Map)); Ck(TEXT("赛事页开着时地图键无效"), !Mp->IsOpen() && R.PageOpen()); Tap(EKeys::Escape); Ck(TEXT("Esc 只关赛事页，不弹菜单"), !R.PageOpen() && !Mn->IsOpen()); Wait(.5); return;
		case 4: Ck(TEXT("关页后恢复运行"), !bStop && !FSASettings::Get().bMenuOpen); Tap(EKeys::Escape); Wait(.5); return;
		case 5: Row(TEXT("赛事")); Wait(.5); return;
		case 6: while (R.Selected() != 3) Tap(EKeys::Down); Tap(EKeys::Enter); Ck(TEXT("选滨江短环并开始"), R.bRacing && R.Ph == USARace::EPhase::Prep); Tap(EKeys::Escape); Wait(.1); return;
		case 7: if (Mn->IsOpen()) { Tap(EKeys::Escape); } if (R.Ph != USARace::EPhase::Run) { if (Now - Nx > 30) { Ck(TEXT("就位超时"), false); Done(); On = 0; } return; } Wait(1.5); return;
		case 8: C->bAutoKeys = true; Tap(FSASettings::Get().K(ESAKey::Map)); Ck(TEXT("比赛中能看大地图，比赛暂停"), Mp->IsOpen() && R.bRacing); Rt0 = R.Clock; Wait(1); return;
		case 9: Ck(FString::Printf(TEXT("大地图读到检查点 %d 道，暂停不走表"), Mp->Gates().Num()), Mp->Gates().Num() == R.G.Num() && FMath::Abs(R.Clock - Rt0) < .02); Snap(TEXT("map_big")); Wait(1); return;
		case 10: Tap(EKeys::Escape); Ck(TEXT("关地图，比赛继续"), !Mp->IsOpen() && R.bRacing && !Mn->IsOpen()); Wait(.5); return;
		case 11: Snap(TEXT("map_mini")); Wait(1); return;
		case 12: Tap(EKeys::Escape); Wait(.5); return;
		case 13: Row(TEXT("车库")); Ck(TEXT("比赛中菜单进不了车库"), !C->bGarage && R.bRacing && !Mn->IsOpen()); Wait(.5); return;
		case 14: Tap(EKeys::Escape); Wait(.5); return;
		case 15: Row(TEXT("赛事")); Ck(TEXT("比赛中菜单的赛事页是暂停页"), R.PageOpen() && R.Page->Page == SSARacePage::Pause); Wait(.6); return;
		case 16: Snap(TEXT("pause")); Wait(1); return;
		case 17: Tap(EKeys::Right); Tap(EKeys::Enter); Ck(TEXT("暂停页重来"), R.bRacing && R.Ph == USARace::EPhase::Prep && !R.PageOpen()); Wait(.1); return;
		case 18: if (R.Ph != USARace::EPhase::Run) return; Tap(EKeys::Escape); Wait(.5); return;
		case 19: Row(TEXT("重置车辆")); Ck(TEXT("比赛中重置：计时继续、仍在比赛"), R.bRacing && R.Resets0 == 1); Wait(1); return;
		case 20: Tap(EKeys::Escape); Wait(.5); return;
		case 21: Row(TEXT("赛事")); Wait(.5); return;
		case 22: Tap(EKeys::Right, 2); Tap(EKeys::Enter); Ck(TEXT("放弃，回漫游"), !R.bRacing && R.Ph == USARace::EPhase::Roam && !R.PageOpen()); Wait(1); return;
		case 23: Tap(EKeys::Escape); Wait(.5); return;
		case 24: Row(TEXT("车库")); Ck(TEXT("放弃后又能进车库"), C->bGarage); Wait(.5); return;
		case 25: Tap(EKeys::Escape); Wait(.5); return;
		case 26: Ck(TEXT("离开车库"), !C->bGarage); Done(); On = 0; return;
		} return;
	}
	if (Mode == TEXT("road"))   // 五条路线的路面纵断面：左右与中线三条，每 0.2 m 一点，找车底会磕到的坎和折角
	{
		for (const auto& Q : All)
		{
			const FSARoute* Rt = R.Data(Q.Id); if (!Rt) continue; int32 Nr = 0; double LastS = -100; FCollisionQueryParams Pm(NAME_None, false, C); const int32 N = Rt->Num();
			for (float Y : { -200.f, 0.f, 200.f })
			{
				TArray<FVector2D> L; TArray<FString> Nm; for (int32 I = 0; I < N; ++I) { const FVector A = Rt->Pos[I], B = Rt->Pos[(I + 1) % N], Ra = FVector::CrossProduct(FVector::UpVector, Rt->Dir(I)).GetSafeNormal(), Rb = FVector::CrossProduct(FVector::UpVector, Rt->Dir((I + 1) % N)).GetSafeNormal(); const double Ln = FVector::Dist2D(A, B); const int32 K = FMath::Max(FMath::RoundToInt(Ln / 20), 1);
					for (int32 J = 0; J < K; ++J) { const double F = double(J) / K; const FVector P = FMath::Lerp(A, B, F) + FMath::Lerp(Ra, Rb, F) * Y; FHitResult H; const bool b = R.GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 120), P - FVector(0, 0, 200), ECC_Visibility, Pm); const auto* Mc = Cast<UStaticMeshComponent>(H.GetComponent()); L.Add({ Rt->S[I] + Ln * F, b ? H.ImpactPoint.Z : 1e6 }); Nm.Add(b ? GetNameSafe(Mc ? Mc->GetStaticMesh() : nullptr) : FString(TEXT("无"))); } }
				for (int32 I = 8; I + 8 < L.Num(); ++I) { const double Z = L[I].Y; if (Z > 1e5) { if (L[I].X - LastS > 300) { ++Nr; LastS = L[I].X; UE_LOG(LogTemp, Display, TEXT("SA_ROAD %d 里程 %.1f 横 %.0f 没有路面"), Q.Id, L[I].X / 100, Y); } continue; } if (L[I - 8].Y > 1e5 || L[I + 8].Y > 1e5 || L[I + 1].Y > 1e5) continue; const double Sp = FMath::Abs(L[I + 1].Y - Z), D0 = FMath::RadiansToDegrees(FMath::Atan2(Z - L[I - 8].Y, L[I].X - L[I - 8].X)), D1 = FMath::RadiansToDegrees(FMath::Atan2(L[I + 8].Y - Z, L[I + 8].X - L[I].X));
					if ((Sp > 9 || D1 - D0 > 9 || D0 - D1 > 12) && FMath::Abs(L[I].X - LastS) > 500) { ++Nr; LastS = L[I].X; const FVector P = Rt->Pos[Rt->Ahead(0, L[I].X)]; UE_LOG(LogTemp, Display, TEXT("SA_ROAD %d 里程 %.1f 横 %.0f 台阶 %.0f cm 坡 %.1f° → %.1f° %s 位置 %.1f %.1f %.1f"), Q.Id, L[I].X / 100, Y, Sp, D0, D1, *Nm[I], P.X / 100, -P.Y / 100, P.Z / 100); } }
				if (float A = 0; FParse::Value(FCommandLine::Get(), *FString::Printf(TEXT("SARoad%d="), Q.Id), A)) { FString Tx; for (int32 I = 0; I < L.Num(); ++I) if (FMath::Abs(L[I].X - A * 100) < 1800) Tx += FString::Printf(TEXT("%.1f:%.2f%s "), L[I].X / 100, L[I].Y / 100, Nm[I].StartsWith(TEXT("W_junction")) ? TEXT("j") : TEXT("")); UE_LOG(LogTemp, Display, TEXT("SA_ROAD %d 横 %.0f 剖面 %s"), Q.Id, Y, *Tx); }
				LastS = -100;
			}
			UE_LOG(LogTemp, Display, TEXT("SA_ROAD 路线 %d 可疑 %d 处"), Q.Id, Nr);
		}
		Done(); On = 0; return;
	}
	if (Mode == TEXT("flow"))
	{
		static FVector P0; static double C0 = 0, Mv = 0, Wn = 0; static int32 N0 = 0, Tiles0 = 0; static bool bAll = false; static int32 Sub = 0; static TArray<int32> Ls; if (!Ls.Num()) { FString S; if (FParse::Value(FCommandLine::Get(), TEXT("SACalRoutes="), S, false)) { TArray<FString> Q; S.ParseIntoArray(Q, TEXT(",")); for (const FString& Y : Q) Ls.Add(FCString::Atoi(*Y)); } else Ls = { 1, 3, 7, 9, 10 }; }
		switch (St)
		{
		case 0:
		{
			// 计时精度：已知匀速穿过终点线，相位任意，和解析解比
			Ck(FString::Printf(TEXT("起点 %d 个"), R.Starts().Num()), R.Starts().Num() == 5); double E = 0; const auto Sv = X->Route; for (int32 K = 0; K < 200; ++K) { FSAGate G; G.C = FVector::ZeroVector; G.D = FVector(1, 0, 0); G.R = FVector(0, 1, 0); const double V = 800 + K * 37, S0 = -V * (1 + K * .00713), Tr = -S0 / V; R.G = { G }; R.SecG[0] = R.SecG[1] = 5; R.Next = 0; R.Miss = 0; R.bHave = false; R.StartN = 0; R.Ph = USARace::EPhase::Run; R.Cur = 1; R.Fin = USARace::FResult(); R.Fin.Car = TEXT("ae86"); R.Rec0 = FSAGhost(); for (int64 N = 1; N < 400 && R.Ph == USARace::EPhase::Run; ++N) { const double Tn = N / 120.; R.Sample({ N, 1.f / 120, 0, FVector(S0 + V * Tn, 0, 50), FQuat::Identity }); } E = FMath::Max(E, FMath::Abs(R.Clock - Tr)); }
			Ck(FString::Printf(TEXT("过线计时误差 %.6f s（1 步 = 0.008333 s）"), E), E < 1 / 120.); R.G.Reset(); R.Leave(); X->Route = Sv; Go(1); return;
		}
		case 1: { R.OpenPage(); Ck(TEXT("选择页打开并暂停"), R.PageOpen() && R.GetWorld()->IsPaused()); Go(2); return; }
		case 2: { if (Now - Rt0 < .3) return; for (int32 I = 0; I < 5 && R.Selected() != Ls[Ri]; ++I) Key(EKeys::Down); Ck(FString::Printf(TEXT("选到 %s"), FSARouteInfo::Of(Ls[Ri]).Name), R.Selected() == Ls[Ri]); if (Ri == 0) { Key(EKeys::Right); Key(EKeys::Enter); Go(20); return; } Key(EKeys::Enter); Go(3); return; }   // 第一条先试“前往起点”
		case 20: { if (R.Ph != USARace::EPhase::Roam || R.Veil > 0 || W - T < 3) return; const FStart& S = *R.Starts().FindByPredicate([&](const FStart& Q) { return Q.Route == Ls[0]; }); const float D = FVector::Dist2D(C->GetActorLocation(), S.P); Ck(FString::Printf(TEXT("前往起点：离光圈中心 %.2f m 四轮 %d 手刹 %d 速度 %.2f"), D / 100, C->WheelsOnGround(), C->bParked, C->GetVelocity().Size()), D < 150 && C->WheelsOnGround() == 4 && C->bParked && C->GetVelocity().Size() < 5); Ck(TEXT("光圈内停稳出现开赛提示"), R.Still > .15f && R.InRing == Ls[0]); Key(FSASettings::Get().K(ESAKey::Race)); Ck(TEXT("按键开赛"), R.Ph == USARace::EPhase::Prep && R.bRacing); Go(3); return; }
		case 3:
		{
			if (R.Ph != USARace::EPhase::Grid) { if (W - T > 15) { Ck(TEXT("就位超时"), false); Done(); On = 0; } return; } if (Sub == 0) { Sub = 1; P0 = C->GetActorLocation(); Mv = 0; }   // 倒数：踩满油门，车不动、手刹锁住
			C->bAutoKeys = true; C->KeyThrottle = 1; Mv = FMath::Max(Mv, FVector::Dist(P0, C->GetActorLocation())); if (R.Clock < -.1) { static double Rp; Rp = R.Clock < -1 ? 0 : FMath::Max(Rp, C->Sim().rpm()); if (Sub != 2 && R.Clock > -.1 - FMath::Max(.03, Dt * 1.1)) { Ck(FString::Printf(TEXT("倒数中全油门 %.0f 转，车移动 %.1f cm，手刹锁住"), Rp, Mv), Mv < 12 && Rp > 2500); Ck(FString::Printf(TEXT("起跑位置在线前 %.1f m"), -((C->GetActorLocation() - X->Route.Pos[0]) | X->Route.Dir(0)) / 100), true); const ASACity* Ct = R.City.Get(); Ck(FString::Printf(TEXT("走廊 %d 格，光门 %d 道"), Ct ? Ct->CorridorTiles() : 0, R.G.Num()), Ct && Ct->CorridorTiles() > 10 && R.G.Num() % 3 == 0); X->SetGarage(true); Ck(TEXT("比赛中进不了车库"), !C->bGarage); Sub = 2; } } if (Sub == 2 && (R.Clock > -.05 || Dt > .03)) { Sub = 0; Wn = 0; Go(4); } return;
		}
		case 4:   // 正常跑完；半路暂停 60 帧、重置一次
			Drive(); if (R.Ph == USARace::EPhase::Run && Wn == 0) { Wn = W - R.Clock; } if (Ri == 0 && Sub == 0 && R.Clock > 20) { Sub = 1; C0 = R.Clock; R.Player()->SetPause(true); Rt0 = Now; N0 = 0; } if (Sub == 1) { if (++N0 < 60 || Now - Rt0 < 2) return; Ck(FString::Printf(TEXT("暂停 %.1f s 不走表，差 %.4f"), Now - Rt0, R.Clock - C0), FMath::Abs(R.Clock - C0) < .04); R.Player()->SetPause(false); Sub = 2; T = W; return; }
			if (Ri == 0 && Sub == 2 && R.Clock > 32) { Sub = 3; C0 = R.Clock; P0 = C->GetActorLocation(); const int32 Pg = R.Prog, Nx = R.Next; X->ResetCar(); const int32 Q = R.Prog; Ck(FString::Printf(TEXT("比赛中重置：回到赛道后方 %d 点，不越过检查点"), Pg - Q), Q <= Pg && Q < R.G[Nx].I && R.Next == Nx && FMath::Abs(X->Route.Lateral(X->Idx, C->GetActorLocation())) < X->Route.Width[X->Idx] / 2); T = W; } if (Sub == 3 && W - T > 1) { Ck(FString::Printf(TEXT("重置后计时照走 %.2f s，四轮 %d"), R.Clock - C0, C->WheelsOnGround()), C->WheelsOnGround() >= 3 && FMath::Abs(R.Clock - C0 - (W - T)) < .05); Sub = 4; }
			{ static int32 Mr = -1; if (Mr != Ri && R.Ph == USARace::EPhase::Run && R.Next >= 2) if (const auto* Mp = R.GetWorld()->GetSubsystem<USAMap>()) { Mr = Ri; double E = 0; const auto& A = Mp->Gates(); for (int32 K = 0; K < FMath::Min(A.Num(), R.G.Num()); ++K) E = FMath::Max(E, FVector::Dist(A[K], R.G[K].C)); Ck(FString::Printf(TEXT("地图读到检查点 %d/%d，下一个 %d（比赛 %d），位置差 %.2f m，赛道 %s"), A.Num(), R.G.Num(), Mp->Gate(), R.Next, E / 100, Mp->Circuit() ? TEXT("有") : TEXT("无")), Mp->Racing() && A.Num() == R.G.Num() && FMath::Abs(Mp->Gate() - R.Next) <= 1 && E < 1 && Mp->Circuit()); } }
			if (R.Ph == USARace::EPhase::Done && Sub != 9) { Sub = 9; const auto& Q = R.Result(); Ck(FString::Printf(TEXT("%s 完赛 %.4f s 分段 %.3f / %.3f 漏 %d 重置 %d 奖牌 %d"), FSARouteInfo::Of(R.Cur).Name, Q.T, Q.Sec[0], Q.Sec[1], Q.Missed, Q.Resets, Q.Medal), Q.bValid && Q.Sec[0] > 5 && Q.Sec[1] > Q.Sec[0] && Q.T > Q.Sec[1]); Ck(FString::Printf(TEXT("与世界时钟的差 %.4f s（含一帧取样误差）"), Q.T - (W - Wn)), FMath::Abs(Q.T - (W - Wn)) < .05); Ck(FString::Printf(TEXT("幽灵车 %d 帧，与用时相差 %.2f s"), R.Rec0.K.Num(), Q.T - R.Rec0.K.Num() * .1f), FMath::Abs(Q.T - R.Rec0.K.Num() * .1f) < .2f); T = W; }
			if (Sub == 9 && R.PageOpen()) { Sub = 0; Ck(TEXT("自动弹出结算页"), true); Go(5); } if (W - T > 420) { Ck(FString::Printf(TEXT("路线 %d 跑不完，停在检查点 %d/%d"), R.Cur, R.Next, R.G.Num()), false); Done(); On = 0; } return;
		case 5: if (Now - Rt0 < .3) return; Key(EKeys::Enter); Ck(TEXT("结算页“重来”"), R.Ph == USARace::EPhase::Prep && !R.PageOpen() && R.bRacing); Go(6); return;
		case 6:
			Drive(); if (R.Ph != USARace::EPhase::Run || R.Clock < 6) return; if (Sub == 0) { Sub = 1; Ck(FString::Printf(TEXT("重来后从零计时 %.2f，检查点从头，幽灵车%s"), R.Clock, R.Rival ? (R.Fx->GhostShown() ? TEXT("在放") : TEXT("没显示")) : TEXT("无")), R.Next <= 1 && R.Clock < 7 && (FSASave::Off() || (R.Rival && R.Fx->GhostShown()))); { FTransform Gx; float S; if (R.Rival && R.Rival->At(3, Gx, S)) Ck(FString::Printf(TEXT("幽灵车 3 s 处离赛道中线 %.1f m"), FMath::Abs(X->Route.Lateral(X->Route.Nearest(Gx.GetLocation()), Gx.GetLocation())) / 100), FMath::Abs(X->Route.Lateral(X->Route.Nearest(Gx.GetLocation()), Gx.GetLocation())) < 700); }
				// 跳过一道门：先提示，过后一道门时记漏
				const int32 J = X->Route.Ahead(R.G[1].I, 2400); FTransform Y; if (C->Settle(X->Route.Pos[J], X->Route.Dir(J).Rotation().Yaw, Y)) { C->Chassis->Teleport(Y, 1500); X->Idx = J; R.Prog = J; } T = W; return; }
			if (Sub == 1 && W - T > .4) { Sub = 2; Ck(TEXT("漏检查点有提示"), R.bWarn && R.Msg.Contains(TEXT("漏"))); return; } if (Sub == 2 && (R.Miss > 0 || W - T > 25)) { Sub = 0; Ck(FString::Printf(TEXT("穿过下一道门后记漏 %d"), R.Miss), R.Miss > 0); Stop(); C0 = R.Clock; if (auto* Q = R.GetWorld()->GetSubsystem<USASpots>()) { const FString B0 = C->Vis->Spec().Id; Q->Press(); Ck(TEXT("比赛中不能换乘"), !C->bSwapping && Q->Prompt().IsEmpty() && C->Vis->Spec().Id == B0); } R.OpenPage(); Go(7); } return;
		case 7: if (Now - Rt0 < .3) return; Ck(TEXT("比赛中打开的是暂停页"), R.PageOpen() && R.Page->Page == SSARacePage::Pause); Key(EKeys::Right); Key(EKeys::Right); Key(EKeys::Enter); Ck(TEXT("放弃后回漫游"), !R.bRacing && R.Ph == USARace::EPhase::Roam && !R.PageOpen() && R.G.Num() && !C->Chassis->Tape->bOn && C->Chassis->Tape->Hold == 0); if (++Ri >= Ls.Num()) { Go(8); return; } Go(1); return;
		case 8: if (W - T < 1) return; { int32 N = 0; for (int32 Id : Ls) N += FSASave::Get().Best(Id, R.CarId()) != nullptr; Ck(FString::Printf(TEXT("成绩存了 %d 条路线"), N), N == Ls.Num()); }
			// 片头：开赛、前往、打开赛事页、开赛键都不接受；比赛中返回片头等于放弃
			for (int32 K = 0; K < 2; ++K) { (K ? C->bViewLock : X->bAttract) = true; R.Begin(3); const bool a = R.Ph == USARace::EPhase::Roam && !R.bRacing; R.GoTo(3); const bool b = R.Ph == USARace::EPhase::Roam; R.OpenPage(); const bool c = !R.PageOpen(); R.Still = 1; R.InRing = 3; Key(FSASettings::Get().K(ESAKey::Race)); const bool d = R.Ph == USARace::EPhase::Roam && !R.bRacing; R.Still = 0; X->bAttract = C->bViewLock = false; Ck(FString::Printf(TEXT("%s期间：开赛 %d 前往 %d 赛事页 %d 开赛键 %d 都被拒"), K ? TEXT("视角锁") : TEXT("片头"), a, b, c, d), a && b && c && d); }
			R.Begin(3); Go(9); return;
		case 9: if (R.Ph != USARace::EPhase::Run || R.Clock < 2) { if (W - T > 25) { Ck(TEXT("再次开赛超时"), false); Done(); On = 0; } return; } C->bViewLock = true; Go(10); return;
		case 10: if (W - T < .2) return; Ck(TEXT("比赛中返回片头：本局放弃，界面收起"), !R.bRacing && R.Ph == USARace::EPhase::Roam && R.Veil <= 0 && !C->Chassis->Tape->bOn && !R.PageOpen()); C->bViewLock = false; Done(); On = 0; return;
		} return;
	}
	if (Mode == TEXT("pages"))   // 赛事页四种比法、三种结算页、地图的截图
	{
		static int32 K = 0; if (St == 0) { if (Now - Rt0 < 8 || W < 5 || X->WarmAt >= 0) return; if (!R.PageOpen()) { R.OpenPage(); Rt0 = Now - 7; return; } if (K < 4) { R.Page->SetMd(K); St = 1; Rt0 = Now; return; } R.ClosePage(); if (auto* Mp = R.GetWorld()->GetSubsystem<USAMap>()) Mp->Open(); Go(3); return; }
		if (St == 1) { if (Now - Rt0 < .8) return; Snap(FString::Printf(TEXT("pick%d"), K++)); St = 2; Rt0 = Now; return; } if (St == 2) { if (Now - Rt0 < .8) return; St = 0; Rt0 = Now - 9; return; }
		if (St == 3) { if (Now - Rt0 < 2) return; Snap(TEXT("map_acts")); Go(4); return; } if (St == 4) { if (Now - Rt0 < 1) return; if (auto* Mp = R.GetWorld()->GetSubsystem<USAMap>()) Mp->Close(); K = 0; Go(5); return; }
		if (St == 5) { static const int32 Md[] = { 1, 2, 3 }; if (K > 2) { Done(); On = 0; return; } R.BeginAs(Md[K], 3); Go(6); return; } if (St == 6) { if (R.Ph != USARace::EPhase::Run || R.Clock < 2) return; if (R.Foes.Num() > 1) { R.Foes[0].T = 88.4; R.Foes[1].T = 97.1; } if (K == 1) if (auto* Q = USAStreet::Of(&R)) Q->Drift.Total = 2870; R.Finish(91.25); Go(7); return; }
		if (St == 7) { if (!R.PageOpen()) return; Go(8); return; } if (St == 8) { if (Now - Rt0 < .8) return; Snap(FString::Printf(TEXT("result%d"), K + 1)); Go(9); return; } if (St == 9) { if (Now - Rt0 < .8) return; R.ClosePage(); R.Leave(); ++K; Go(5); } return;
	}
	if (Mode == TEXT("shots"))   // 需要渲染；-SASave 指到 flow 用过的目录就有幽灵车
	{
		static int32 Rid = 3; static bool bIn = false; if (!bIn) { bIn = true; FParse::Value(FCommandLine::Get(), TEXT("SACalRoutes="), Rid); Rt0 = Now; } X->WarmAt = -1; const TCHAR* K = X->TimeMode ? TEXT("night") : TEXT("day"); auto Hour = [&](int32 H) { if (R.City.IsValid()) { X->TimeMode = H; R.City->SetTime(ESATime(H)); C->SetLamps(H > 0); X->bNight = H > 0; } };
		static TArray<float> At; static int32 Ai = 0; static float Hold = 0; static bool bAgain = false;
		switch (St)
		{
		case 0: { static bool bDay = false; if (!bDay) { bDay = true; Hour(0); } } if (Now - Rt0 < 12 || W < 5) return; FSASave::Get().Tips = 0; Snap(TEXT("roam_tip")); Go(1); return;
		case 1: if (W - T < .5) return; R.GoTo(Rid); Go(2); return;
		case 2: if (R.Ph != USARace::EPhase::Roam || R.Veil > 0 || W - T < 4) return; if (Ai == 0) { Snap(FString::Printf(TEXT("ring_%s"), K)); Ai = 1; T = W; return; } if (W - T < .4 + 3.6) return; if (Ai == 1) { Ai = 0; R.OpenPage(); Go(3); } return;
		case 3: if (Now - Rt0 < 1.2) return; if (Ai == 0) { Snap(TEXT("pick")); Ai = 1; Rt0 = Now; return; } Ai = 0; Key(EKeys::Enter); Go(4); return;
		case 4: if (R.Ph != USARace::EPhase::Grid) return; if (R.Clock > -1.6) { Snap(FString::Printf(TEXT("grid_%s"), K)); Go(5); } return;
		case 5:   // 每道门前约 30 m 拍一张；中途切到夜里
		{
			// 起步先停 2 s，让幽灵车开到前面拍一张
			if (R.Ph == USARace::EPhase::Run && R.Clock < 3.8) { static double Gs = 0; C->bAutoKeys = true; Stop(); if (R.Clock > 3.3 && W - Gs > 5) { Gs = W; Snap(FString::Printf(TEXT("ghost_%s"), K)); } return; } if (bAgain && R.Clock > 5) { Done(); On = 0; return; }
			Drive(); if (R.Ph == USARace::EPhase::Done) { if (R.PageOpen()) Go(6); return; } static int32 Got = -1; if (R.Next != Got && R.G.IsValidIndex(R.Next)) { const double D = (R.G[R.Next].C - C->GetActorLocation()) | R.G[R.Next].D; if (D < 3400 && D > 600 && FVector::Dist(R.G[R.Next].C, C->GetActorLocation()) < 4500 && (((R.G[R.Next].C - C->GetActorLocation()).GetSafeNormal2D() | C->GetActorForwardVector().GetSafeNormal2D()) > .955)) { Got = R.Next; UE_LOG(LogTemp, Display, TEXT("SA_RACE_T 门 %d 距 %.1f m 左 %.0f 右 %.0f 顶 %.0f %s 车 %s"), Got, D / 100, R.G[Got].WL, R.G[Got].WR, R.G[Got].Top, *R.Fx->GateInfo(Got), *C->GetActorLocation().ToCompactString()); Snap(FString::Printf(TEXT("gate%02d_%s"), Got, K)); Hold = R.Clock; } } if (R.Next == R.G.Num() / 2 && X->TimeMode == 0 && R.Clock > Hold + .5) Hour(2); static bool bSp = false; if (!bSp && R.Next == R.SecG[0] + 1 && Now - R.SplitT < 1 && Now - R.SplitT > .2) { bSp = true; Snap(TEXT("split")); } return;
		}
		case 6: if (Now - Rt0 < 1) return; Snap(TEXT("result")); Go(7); return;
		case 7: if (Now - Rt0 < 1.5) return; R.ClosePage(); R.Leave(); R.GoTo(Rid); Go(8); return;
		case 8: if (R.Ph != USARace::EPhase::Roam || R.Veil > 0 || W - T < 4) return; Snap(FString::Printf(TEXT("ring_%s"), K)); Go(9); return;
		case 9: if (W - T < 1.5) return; bAgain = true; R.Begin(Rid); Go(4); return;
		} return;
	}
	Ck(TEXT("没有这个走查：") + Mode, false); Done(); On = 0;
}
