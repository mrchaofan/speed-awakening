#include "SAShell.h"
#include "SAAttract.h"
#include "SACar.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAMenu.h"
#include "SASettings.h"
#include "Dom/JsonValue.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/GameViewportClient.h"
#include "EngineUtils.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/GameUserSettings.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/InputDeviceSubsystem.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "Misc/CommandLine.h"
#include "Misc/CoreDelegates.h"
#include "Misc/FileHelper.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "RHI.h"
#include "RHIStats.h"
#include "Styling/CoreStyle.h"
#include "UnrealClient.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#if PLATFORM_MAC
#include <sys/sysctl.h>
#endif

namespace
{
	/** 运行期必须有的数据。新增随包数据时在这里加一行；Scripts/check_pack.py 会对照源码、Build.cs 与本表，三处不一致就报错 */
	struct FNeed { const TCHAR *File, *Magic, *What; int32 Min; bool bLater = false; };   // bLater：功能还没合并时可以没有这个文件；一旦打进包（files.lst 里有）就必须齐全
	const FNeed Need[] = {
		{ TEXT("city_inst.bin"), TEXT("SAI1"), TEXT("城市摆放"), 64 }, { TEXT("city_path.bin"), TEXT("SAP1"), TEXT("轻轨与路灯"), 64 }, { TEXT("city_move.bin"), TEXT("SAV1"), TEXT("车流"), 64 }, { TEXT("city_static.txt"), TEXT(""), TEXT("城市网格名单"), 64 },
		{ TEXT("guards.bin"), TEXT("SAGD"), TEXT("护栏"), 16 }, { TEXT("props.bin"), TEXT("SAPR"), TEXT("街具"), 16 }, { TEXT("hulls.bin"), TEXT("SAH1"), TEXT("车辆碰撞"), 64 },
		{ TEXT("cars.json"), TEXT(""), TEXT("车辆零件"), 64 }, { TEXT("physics.txt"), TEXT(""), TEXT("车辆参数"), 64 }, { TEXT("sound.txt"), TEXT(""), TEXT("引擎声参数"), 64 }, { TEXT("spots.txt"), TEXT(""), TEXT("停车点"), 16 },
		{ TEXT("roadnet.bin"), TEXT("SAN1"), TEXT("导航路网"), 64 }, { TEXT("map.bin"), TEXT("SAB1"), TEXT("地图底图"), 64 }, { TEXT("race.txt"), TEXT(""), TEXT("赛事"), 16, true }, { TEXT("zones.bin"), TEXT("SAZN"), TEXT("重置区"), 44, true }, { TEXT("acts.txt"), TEXT(""), TEXT("街头玩法"), 64, true }, { TEXT("ghost.txt"), TEXT(""), TEXT("女鬼位置"), 64 }, { TEXT("cockpit.txt"), TEXT(""), TEXT("座舱视角"), 64, true },
		{ TEXT("route1.bin"), TEXT("SAR1"), TEXT("路线 1"), 64 }, { TEXT("route3.bin"), TEXT("SAR1"), TEXT("路线 3"), 64 }, { TEXT("route7.bin"), TEXT("SAR1"), TEXT("路线 7"), 64 }, { TEXT("route9.bin"), TEXT("SAR1"), TEXT("路线 9"), 64 }, { TEXT("route10.bin"), TEXT("SAR1"), TEXT("路线 10"), 64 } };
	/** 抽查几个关键资产包，主内容包缺失或没挂上时能认出来 */
	const TCHAR* Packs[] = { TEXT("/Game/City/Meshes/W_terrain"), TEXT("/Game/City/Materials/MPC_City"), TEXT("/Game/Cars/Meshes/T_car_e46gtr"), TEXT("/Game/FX/M_FxSmoke"), TEXT("/Game/Audio/M_Title"), TEXT("/Game/Ghost/SM_Ghost") };
	const TCHAR* Redo = TEXT("请把整个“速度觉醒”程序重新拷贝或重新解压一次，再打开。设置和成绩不在程序里，不会丢。");

	int32 MemGB() { return FMath::RoundToInt(FPlatformMemory::GetConstants().TotalPhysical / 1073741824.0); }
	FString Chip()
	{
#if PLATFORM_MAC
		char B[128] = {}; size_t N = sizeof(B) - 1; if (sysctlbyname("machdep.cpu.brand_string", B, &N, nullptr, 0) == 0) return UTF8_TO_TCHAR(B);
#endif
		return GRHIAdapterName;
	}
	void Quit() { FPlatformMisc::RequestExit(false); }

	/** 排在最前：记下最近用的设备；错误页打开时只认退出键，其余全部吃掉 */
	class FSAShellIn : public IInputProcessor
	{
	public:
		TWeakObjectPtr<USAShell> S; virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}
		virtual bool HandleKeyDownEvent(FSlateApplication&, const FKeyEvent& E) override
		{
			const FKey K = E.GetKey(); if (!S.IsValid()) return false; S->Saw(K.IsGamepadKey()); if (!S->ErrorOpen() || E.IsCommandDown()) return false;
			for (const FKey& X : { EKeys::Escape, EKeys::Enter, EKeys::SpaceBar, EKeys::Gamepad_FaceButton_Bottom, EKeys::Gamepad_FaceButton_Right, EKeys::Gamepad_Special_Right }) if (K == X && !E.IsRepeat()) Quit(); return true;
		}
		virtual bool HandleAnalogInputEvent(FSlateApplication&, const FAnalogInputEvent& E) override { if (S.IsValid() && E.GetKey().IsGamepadKey() && FMath::Abs(E.GetAnalogValue()) > .3f) S->Saw(true); return S.IsValid() && S->ErrorOpen(); }
		virtual const TCHAR* GetDebugName() const override { return TEXT("SAShell"); }
	};
}

// ---------------------------------------------------------------- 命令行

FString sashell::CleanArgs(const FString& Cmd)
{
	// FParse 不分大小写，且只要求前一个字符不是字母，所以按同样的宽度找；斜杠后面的当成路径，不误伤
	FString O, T; const TCHAR* P = *Cmd; auto Is = [](const TCHAR* C) { if (FCString::Strnicmp(C, TEXT("SA"), 2)) return false; for (const TCHAR* K : { TEXT("Save"), TEXT("Sandbox"), TEXT("Safe") }) if (!FCString::Strnicmp(C, K, FCString::Strlen(K))) return false; return true; };
	while (*P)
	{
		while (FChar::IsWhitespace(*P)) ++P; if (!*P) break; T.Reset(); bool q = false; for (; *P && (q || !FChar::IsWhitespace(*P)); ++P) { if (*P == '"') q = !q; T.AppendChar(*P); }
		bool bDrop = false; for (int32 I = 0; I + 1 < T.Len() && !bDrop; ++I) bDrop = (I == 0 || (!FChar::IsAlpha(T[I - 1]) && (T[I - 1] != '/' || I == 1))) && Is(*T + I);
		for (const TCHAR* K : { TEXT("-SAMode=race"), TEXT("-SAMode=roam") }) if (T.Equals(K, ESearchCase::IgnoreCase)) bDrop = false; if (!bDrop) { if (!O.IsEmpty()) O += TEXT(" "); O += T; }
	}
	return O;
}
bool sashell::Testing()
{
#if UE_BUILD_SHIPPING
	return false;
#else
	static const bool b = [] { const FString C = FCommandLine::Get(); TArray<FString> W; C.ParseIntoArrayWS(W); for (const FString& X : W) if (X.StartsWith(TEXT("-SA"), ESearchCase::CaseSensitive) && !X.StartsWith(TEXT("-SAMode=")) && !X.StartsWith(TEXT("-SASet=")) && !X.StartsWith(TEXT("-SALimit="))) return true; return false; }(); return b;
#endif
}

// ---------------------------------------------------------------- 数据核对

const TArray<FString>& sashell::Problems()
{
	static TArray<FString> L; static bool bDone = false; if (bDone) return L; bDone = true; const double T0 = FPlatformTime::Seconds(); const FString Dir = FPaths::ProjectContentDir() / TEXT("Data/"); IFileManager& M = IFileManager::Get();
	TArray<FString> Fake; { FString S; if (FParse::Value(FCommandLine::Get(), TEXT("SABreak="), S, false)) S.ParseIntoArray(Fake, TEXT(",")); }
	TMap<FString, int64> Size; { TArray<FString> W; if (M.FileExists(*(Dir + TEXT("files.lst"))) && FFileHelper::LoadFileToStringArray(W, *(Dir + TEXT("files.lst")))) for (const FString& X : W) { FString A, B; if (X.Split(TEXT(" "), &A, &B)) Size.Add(A, FCString::Atoi64(*B)); } }   // 打包脚本写入的“文件名 字节数”，能认出拷贝一半的文件
	for (const FNeed& N : Need)
	{
		const FString P = Dir + N.File; const int64 Z = Fake.Contains(N.File) ? -1 : M.FileSize(*P); const TCHAR* Why = nullptr; const int64* Want = Size.Find(N.File); if (Z < 0 && N.bLater && !Want && !Fake.Contains(N.File)) continue;
		if (Z < 0) Why = TEXT("找不到"); else if (Z < N.Min || (Want && *Want != Z)) Why = TEXT("不完整");
		else if (N.Magic[0]) { char B[5] = {}; TUniquePtr<FArchive> A(M.CreateFileReader(*P)); if (A) A->Serialize(B, 4); if (!A || FCString::Strcmp(ANSI_TO_TCHAR(B), N.Magic)) Why = TEXT("内容损坏"); }
		if (Why) { L.Add(FString::Printf(TEXT("%s（%s）%s"), N.What, N.File, Why)); UE_LOG(LogTemp, Error, TEXT("SA_SHELL 数据 %s"), *L.Last()); }
	}
	for (const TCHAR* P : Packs) if (Fake.Contains(FPackageName::GetShortName(P)) || !FPackageName::DoesPackageExist(P)) { L.Add(FString::Printf(TEXT("主内容包（%s）找不到"), *FPackageName::GetShortName(P))); UE_LOG(LogTemp, Error, TEXT("SA_SHELL 数据 %s"), *L.Last()); }
	UE_LOG(LogTemp, Display, TEXT("SA_SHELL 数据核对 %d 项，问题 %d，用时 %.1f ms"), int32(UE_ARRAY_COUNT(Need) + UE_ARRAY_COUNT(Packs)), L.Num(), (FPlatformTime::Seconds() - T0) * 1000); return L;
}

void sashell::Boot()
{
	if (IsRunningCommandlet() || GIsEditor) return; if (FPackageName::DoesPackageExist(TEXT("/Game/Maps/Lizibei")) && !FString(FCommandLine::Get()).Contains(TEXT("SABreak=Lizibei"))) return;
	UE_LOG(LogTemp, Error, TEXT("SA_SHELL 找不到城市地图，退出")); if (!FApp::IsUnattended() && FApp::CanEverRender()) FPlatformMisc::MessageBoxExt(EAppMsgType::Ok, *(FString(TEXT("游戏文件不完整：找不到城市地图，没法启动。\n\n")) + Redo), TEXT("速度觉醒")); FPlatformMisc::RequestExitWithStatus(true, 3);
}

// ---------------------------------------------------------------- 画质档

const TCHAR* sashell::TierName(int32 T) { static const TCHAR* N[] = { TEXT("低"), TEXT("中"), TEXT("高") }; return T >= 0 && T < 3 ? N[T] : TEXT("自定义"); }
/** 三档对应引擎的 1、2、3 级。0 级会关掉反弹光与倒影，城市夜景会变样，不用作预设，分项里仍可单独选 */
int32 sashell::Tier()
{
	const UGameUserSettings* U = GEngine ? GEngine->GetGameUserSettings() : nullptr; if (!U) return -1; const int32 V = U->GetGlobalIlluminationQuality(); for (int32 X : { U->GetShadowQuality(), U->GetReflectionQuality(), U->GetTextureQuality(), U->GetVisualEffectQuality(), U->GetPostProcessingQuality(), U->GetViewDistanceQuality(), U->GetAntiAliasingQuality() }) if (X != V) return -1; return V >= 1 && V <= 3 ? V - 1 : -1;
}
void sashell::SetTier(int32 T)
{
	UGameUserSettings* U = GEngine->GetGameUserSettings(); const int32 V = FMath::Clamp(T, 0, 2) + 1; U->SetShadowQuality(V); U->SetReflectionQuality(V); U->SetGlobalIlluminationQuality(V); U->SetTextureQuality(V); U->SetVisualEffectQuality(V); U->SetPostProcessingQuality(V); U->SetViewDistanceQuality(V); U->SetAntiAliasingQuality(V); U->SetFoliageQuality(V); U->SetShadingQuality(V); U->SetLandscapeQuality(V); U->ApplyNonResolutionSettings();
}
/** 只在一台机器（M5 Pro 24 GB）上量过，其余按内存与芯片级别保守估计，玩家随时可改 */
int32 sashell::Recommend(FString& Why)
{
	const int32 G = MemGB(); const FString C = Chip(); const bool bBig = C.Contains(TEXT("Pro")) || C.Contains(TEXT("Max")) || C.Contains(TEXT("Ultra")); const int32 T = G < 16 ? 0 : bBig && G >= 24 ? 2 : 1; Why = FString::Printf(TEXT("%s，内存 %d GB"), *C, G); return T;
}

// ---------------------------------------------------------------- 子系统

bool USAShell::Title() const { const USAAttract* A = GetWorld() ? GetWorld()->GetSubsystem<USAAttract>() : nullptr; return A && A->State != USAAttract::EState::Off; }
ASAGameMode* USAShell::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }

void USAShell::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!Game()) return; T0 = FPlatformTime::Seconds(); const TCHAR* C = FCommandLine::Get(); Font = LoadObject<UFont>(nullptr, TEXT("/Engine/EngineFonts/Roboto.Roboto"), nullptr, LOAD_NoWarn | LOAD_Quiet);
	if (FSlateApplication::IsInitialized()) { const auto P = MakeShared<FSAShellIn>(); P->S = this; In = P; FSlateApplication::Get().RegisterInputPreProcessor(In, 0); }
	if (sashell::Broken())   // 世界子系统先于全部 Actor 开局：这时撤掉城市，GameMode 也不放车，后面就不会读到残缺数据
	{
		TArray<ASACity*> Q; for (TActorIterator<ASACity> I(&W); I; ++I) Q.Add(*I); for (ASACity* X : Q) X->Destroy();
		ShowError(TEXT("游戏文件不完整，没法开始"), sashell::Problems(), Redo); if (!FApp::CanEverRender()) FPlatformMisc::RequestExitWithStatus(false, 3); return;
	}
	const bool bTest = FParse::Param(C, TEXT("SAShellTest")); if (bTest) Step = 0; FParse::Value(C, TEXT("SATier="), Tier0); if (Tier0 >= 0) { sashell::SetTier(Tier0); UE_LOG(LogTemp, Display, TEXT("SA_TIER 临时画质 %s"), sashell::TierName(Tier0)); }
	if (!FSlateApplication::IsInitialized() || !FApp::CanEverRender() || (FSASettings::Auto() && !bTest) || (sashell::Testing() && !bTest)) return;
	Act = FSlateApplication::Get().OnApplicationActivationStateChanged().AddWeakLambda(this, [this](bool bOn) { if (bOn) bAway = false; else if (FSASettings::Get().bFocusPause) { if (Title()) bAway = true; else Pause(TEXT("切到了别的窗口，已自动暂停")); } });   // 片头本来就没有在开车，切走时照常播放（配乐会自己静音）；若恰好在进入驾驶的黑场里切走，进去后再暂停
	Dev = IPlatformInputDeviceMapper::Get().GetOnInputDeviceConnectionChange().AddWeakLambda(this, [this](EInputDeviceConnectionState St, FPlatformUserId, FInputDeviceId) { if (St == EInputDeviceConnectionState::Disconnected && bPad && (Title() || Pause(TEXT("手柄断开了，已自动暂停。重新连上或改用键盘都可以继续")))) bPad = false; });
	if (FSASettings& S = FSASettings::Get(); S.bFresh)   // 第一次运行：没有任何存档
	{
		S.bFresh = false; FString Why; const int32 T = sashell::Recommend(Why); sashell::SetTier(T); GEngine->GetGameUserSettings()->SaveSettings(); S.Save(); UE_LOG(LogTemp, Display, TEXT("SA_SHELL 首次运行 %s，推荐画质 %s"), *Why, sashell::TierName(T));
		S.Hint = FString::Printf(TEXT("已按这台电脑选好画质：%s。可以在 设置 → 画面 里改"), sashell::TierName(T));
	}
}

void USAShell::Deinitialize()
{
	if (FSlateApplication::IsInitialized()) { FSlateApplication::Get().OnApplicationActivationStateChanged().Remove(Act); if (In) FSlateApplication::Get().UnregisterInputPreProcessor(In); } IPlatformInputDeviceMapper::Get().GetOnInputDeviceConnectionChange().Remove(Dev); In.Reset();
	if (Err && GEngine && GEngine->GameViewport) GEngine->GameViewport->RemoveViewportWidgetContent(Err.ToSharedRef()); Err.Reset(); Super::Deinitialize();
}

bool USAShell::Pause(const TCHAR* Why)
{
	ASAGameMode* G = Game(); USAMenu* M = GetWorld()->GetSubsystem<USAMenu>(); if (Err || !G || !G->bPlaced || !M || M->IsOpen() || GetWorld()->IsPaused()) return false; M->Open(); if (!M->IsOpen()) return false; M->Why = Why; UE_LOG(LogTemp, Display, TEXT("SA_SHELL 自动暂停：%s"), Why); return true;
}

void USAShell::ShowError(const FString& Title, const TArray<FString>& L, const FString& Tip)
{
	UE_LOG(LogTemp, Error, TEXT("SA_SHELL 错误页：%s"), *Title); UGameViewportClient* V = GetWorld()->GetGameViewport(); if (!V || Err || !FSlateApplication::IsInitialized()) return; const FLinearColor Mg(1, .25f, .6f), Gr(.75f, .78f, .8f), Cy(.2f, .9f, 1);
	auto Ft = [this](int32 S) { return Font ? FSlateFontInfo(Font.Get(), S, TEXT("Bold")) : FCoreStyle::GetDefaultFontStyle("Bold", S); }; auto Tx = [&](const FString& S, int32 Z, const FLinearColor& C) { return SNew(STextBlock).Text(FText::FromString(S)).Font(Ft(Z)).ColorAndOpacity(C).WrapTextAt(755); };   /* 自动换行要等上一帧的宽度，这里不刷新会截断，直接给定宽度 */
	TSharedRef<SVerticalBox> B = SNew(SVerticalBox); B->AddSlot().AutoHeight()[Tx(TEXT("速度觉醒"), 16, Cy)]; B->AddSlot().AutoHeight().Padding(0, 10, 0, 22)[Tx(Title, 30, FLinearColor::White)];
	for (int32 I = 0; I < FMath::Min(L.Num(), 6); ++I) B->AddSlot().AutoHeight().Padding(0, 3)[Tx(TEXT("·  ") + L[I], 15, Gr)]; if (L.Num() > 6) B->AddSlot().AutoHeight().Padding(0, 3)[Tx(FString::Printf(TEXT("·  还有 %d 项"), L.Num() - 6), 15, Gr)];
	B->AddSlot().AutoHeight().Padding(0, 22, 0, 26)[Tx(Tip, 16, FLinearColor::White)];
	B->AddSlot().AutoHeight().HAlign(HAlign_Left)[SNew(SButton).ButtonColorAndOpacity(Mg).ContentPadding(FMargin(30, 10)).OnClicked_Lambda([] { Quit(); return FReply::Handled(); })[Tx(TEXT("退出游戏"), 17, FLinearColor::White)]];
	B->AddSlot().AutoHeight().Padding(0, 14, 0, 0)[Tx(TEXT("按 Esc、回车或手柄 A 也可以退出"), 12, Gr)];
	Err = SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("GenericWhiteBox")).BorderBackgroundColor(FLinearColor(.004f, .006f, .012f, 1)).HAlign(HAlign_Center).VAlign(VAlign_Center)[SNew(SBox).WidthOverride(760)[B]];
	V->AddViewportWidgetContent(Err.ToSharedRef(), 10000); if (APlayerController* PC = GetWorld()->GetFirstPlayerController()) { PC->SetInputMode(FInputModeUIOnly()); PC->SetShowMouseCursor(true); }
}

void USAShell::Tick(float Dt)
{
	Super::Tick(Dt); const ASAGameMode* G = Game(); if (!G) return; const double T = FPlatformTime::Seconds();
	if (++Fr == 1 && In) { FSlateApplication::Get().UnregisterInputPreProcessor(In); FSlateApplication::Get().RegisterInputPreProcessor(In, 0); }   // 片头、地图、菜单都会抢第一位；等它们都登记完再排到最前，错误页才一定收得到退出键
	if (bAway && !Title() && G->bPlaced) { bAway = false; Pause(TEXT("切到了别的窗口，已自动暂停")); }
	if (Err && !bLate) { if (APlayerController* PC = GetWorld()->GetFirstPlayerController(); PC && !PC->bShowMouseCursor) { PC->SetInputMode(FInputModeUIOnly()); PC->SetShowMouseCursor(true); } }   // 玩家控制器可能晚于子系统出现
	else if (!G->bPlaced && !Err && Fr > 1800 && T - T0 > 90) { bLate = true; ShowError(TEXT("城市没有载入成功"), { TEXT("等了一分半钟，道路仍然没有准备好") }, FString(TEXT("请先退出再打开一次。如果还是这样，")) + Redo); }
	else if (bLate && G->bPlaced && Err) { GetWorld()->GetGameViewport()->RemoveViewportWidgetContent(Err.ToSharedRef()); Err.Reset(); bLate = false; if (APlayerController* PC = GetWorld()->GetFirstPlayerController()) { PC->SetInputMode(FInputModeGameOnly()); PC->SetShowMouseCursor(false); } }
	if (FSASettings& S = FSASettings::Get(); !S.Hint.IsEmpty() && G->bPlaced && !Title() && !GetWorld()->IsPaused()) if (const APlayerController* PC = GetWorld()->GetFirstPlayerController(); PC && PC->GetHUD() && PC->GetHUD()->bShowHUD) { ASAGameMode* Gm = Game(); Gm->Note = S.Hint; Gm->NoteT = GetWorld()->GetTimeSeconds() + 5; S.Hint.Empty(); }   // 片头期间界面是藏着的，等进入驾驶再提示
	if (Tier0 >= 0 && T - MemT > 5) { MemT = T; FTextureMemoryStats S; RHIGetTextureMemoryStats(S); UE_LOG(LogTemp, Display, TEXT("SA_TIER_MEM 档 %s 进程 %.0f MB 流送贴图 %.0f MB 其余贴图与渲染目标 %.0f MB"), sashell::TierName(Tier0), FPlatformMemory::GetStats().UsedPhysical / 1048576.0, S.StreamingMemorySize / 1048576.0, S.NonStreamingMemorySize / 1048576.0); }
#if !UE_BUILD_SHIPPING
	if (Step >= 0) Test(); { static bool bS = false; if (Err && !bS && T - T0 > 4 && FParse::Param(FCommandLine::Get(), TEXT("SAErrorShot"))) { bS = true; FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / TEXT("Shots/error.png"), true, false); MemT = T; } else if (bS && T - MemT > 2 && Err) { MemT = 1e18; FSlateApplication::Get().ProcessKeyDownEvent(FKeyEvent(EKeys::Enter, FModifierKeysState(), 0, false, 0, 0)); } }
#endif
}

/** -SAShellTest：清参数规则、失焦暂停、手柄断开暂停、首次推荐、三档切换、可读性开关、截图 */
void USAShell::Test()
{
#if !UE_BUILD_SHIPPING
	ASAGameMode* G = Game(); USAMenu* M = GetWorld()->GetSubsystem<USAMenu>(); const double T = FPlatformTime::Seconds(); if (!G->bPlaced || !G->Car || !M || T - T0 < 8 || T < StepT) return; FSASettings& S = FSASettings::Get(); FSlateApplication& A = FSlateApplication::Get();
	auto Ck = [&](const TCHAR* N, bool b) { Bad += !b; const TCHAR* R = b ? TEXT("通过") : TEXT("失败"); UE_LOG(LogTemp, Display, TEXT("SA_SHELL_T %s %s"), R, N); }; auto Tap = [&](const FKey& K) { A.ProcessKeyDownEvent(FKeyEvent(K, FModifierKeysState(), 0, false, 0, 0)); A.ProcessKeyUpEvent(FKeyEvent(K, FModifierKeysState(), 0, false, 0, 0)); };
	auto Cv = [](const TCHAR* N) { const IConsoleVariable* C = IConsoleManager::Get().FindConsoleVariable(N); return C ? C->GetFloat() : -1.f; }; auto Snap = [](const TCHAR* N) { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/shell_%s.png"), N), true, false); };
	auto Focus = [&](bool b) { A.OnApplicationActivationStateChanged().Broadcast(b); }; auto Pad = [&](EInputDeviceConnectionState X) { IPlatformInputDeviceMapper::Get().GetOnInputDeviceConnectionChange().Broadcast(X, FPlatformUserId::CreateFromInternalId(0), FInputDeviceId::CreateFromInternalId(0)); };
	if (static const bool bAt = FParse::Param(FCommandLine::Get(), TEXT("SAAttract")); bAt && Pre < 2)   // 加 -SAAttract：先查片头期间切走窗口与断开手柄
	{
		USAAttract* At = GetWorld()->GetSubsystem<USAAttract>(); const bool bOff = At->State == USAAttract::EState::Off;
		if (Pre == 0) { if (At->State != USAAttract::EState::Show) return; Ck(TEXT("片头中不显示画质提示"), !S.Hint.IsEmpty()); Focus(false); Ck(TEXT("片头中切走窗口：不弹菜单，照常播放"), !M->IsOpen() && !GetWorld()->IsPaused()); Focus(true); Ck(TEXT("片头中切回来没有遗留暂停"), !bAway); bPad = true; Pad(EInputDeviceConnectionState::Disconnected); Ck(TEXT("片头中断开手柄：不弹菜单"), !M->IsOpen() && !bPad); At->State = USAAttract::EState::Out; Focus(false); Ck(TEXT("进入驾驶的黑场里切走：先不暂停"), !M->IsOpen() && bAway); ++Pre; return; }
		if (!bOff) { StepT = T + .5; return; } Ck(TEXT("黑场结束后补上暂停"), M->IsOpen() && GetWorld()->IsPaused() && M->Why.Contains(TEXT("窗口"))); Focus(true); Tap(EKeys::Escape); Ck(TEXT("切回来按 Esc 继续"), !M->IsOpen() && !GetWorld()->IsPaused()); ++Pre; StepT = T + 2; return;
	}
	StepT = T + 1.2;
	switch (Step++)
	{
	case 0:
		Ck(TEXT("清参数：测试参数全部去掉"), sashell::CleanArgs(TEXT("-project=\"../../../SpeedAwakening/SpeedAwakening.uproject\" -SAAuto=1 -saauto=2 -SATest -SACar=f40 -x=SAPropTest -SASet=/tmp/a -windowed")) == TEXT("-project=\"../../../SpeedAwakening/SpeedAwakening.uproject\" -windowed"));
		Ck(TEXT("清参数：保留 -SAMode 与引擎参数"), sashell::CleanArgs(TEXT("/Users/Sam/速度觉醒 -SAMode=roam -SAMode=x -SaveToUserDir -ResX=1600")) == TEXT("/Users/Sam/速度觉醒 -SAMode=roam -SaveToUserDir -ResX=1600"));
		Ck(TEXT("数据齐全"), !sashell::Broken()); Ck(TEXT("首次运行已推荐画质"), sashell::Tier() == 2 && !S.bFresh); Snap(TEXT("first")); break;
	case 1: S.bFocusPause = false; Focus(false); Ck(TEXT("关掉失焦暂停后切走不暂停"), !M->IsOpen()); S.bFocusPause = true; Focus(false); Ck(TEXT("切走窗口：暂停并打开菜单"), M->IsOpen() && GetWorld()->IsPaused() && M->Why.Contains(TEXT("窗口"))); Focus(true); Ck(TEXT("切回来不自动继续"), M->IsOpen()); break;
	case 2: Snap(TEXT("focus")); break;
	case 3: Tap(EKeys::Escape); Ck(TEXT("Esc 继续"), !M->IsOpen() && !GetWorld()->IsPaused() && M->Why.IsEmpty()); Tap(EKeys::W); Pad(EInputDeviceConnectionState::Disconnected); Ck(TEXT("用键盘时手柄断开不打扰"), !M->IsOpen()); Tap(EKeys::Gamepad_FaceButton_Top); Ck(TEXT("认出最近用手柄"), bPad); Pad(EInputDeviceConnectionState::Disconnected); Ck(TEXT("用手柄时断开：暂停并打开菜单"), M->IsOpen() && GetWorld()->IsPaused() && M->Why.Contains(TEXT("手柄"))); break;
	case 4: Snap(TEXT("pad")); break;
	case 5: Tap(EKeys::Escape); Tap(EKeys::W); sashell::SetTier(0); StepT = T + 3; break;
	case 6: Ck(TEXT("低档立即生效"), sashell::Tier() == 0 && Cv(TEXT("sg.ShadowQuality")) == 1 && Cv(TEXT("r.Lumen.FinalGatherMethod")) == 0 && Cv(TEXT("r.MaterialQualityLevel")) == 1); Snap(TEXT("tier0")); break;
	case 7: sashell::SetTier(1); StepT = T + 3; break;
	case 8: Ck(TEXT("中档立即生效"), sashell::Tier() == 1 && Cv(TEXT("sg.ShadowQuality")) == 2 && Cv(TEXT("r.LumenScene.SurfaceCache.AtlasSize")) == 3584); Snap(TEXT("tier1")); break;
	case 9: sashell::SetTier(2); StepT = T + 3; break;
	case 10: Ck(TEXT("高档立即生效"), sashell::Tier() == 2 && Cv(TEXT("r.LumenScene.SurfaceCache.AtlasSize")) == 4096); Snap(TEXT("tier2")); break;
	case 11: S.UiScale = 1.3f; S.bContrast = true; S.bBlur = false; ++S.Rev; M->ApplyImage(); Ck(TEXT("动态模糊可关"), !GEngine->GameViewport->EngineShowFlags.MotionBlur); break;
	case 12: Snap(TEXT("hud_big")); break;
	case 13: M->Open(); break;
	case 14: Snap(TEXT("menu_big")); break;
	case 15: S.bBlur = true; ++S.Rev; M->ApplyImage(); Ck(TEXT("动态模糊可开"), GEngine->GameViewport->EngineShowFlags.MotionBlur); break;
	default: UE_LOG(LogTemp, Display, TEXT("SA_SHELL_T 结束 失败 %d 项"), Bad); Step = -1; Quit();
	}
#endif
}
