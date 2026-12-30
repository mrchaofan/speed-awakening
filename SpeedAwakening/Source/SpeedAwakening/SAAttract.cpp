#include "SAAttract.h"
#include "SACar.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAMenu.h"
#include "SASettings.h"
#include "SAShell.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "ContentStreaming.h"
#include "Engine/Console.h"
#include "Engine/Font.h"
#include "Engine/GameViewportClient.h"
#include "EngineUtils.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "RHI.h"
#include "ShaderPipelineCache.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "UnrealClient.h"
#include "Widgets/SLeafWidget.h"

extern RENDERCORE_API uint32 GRenderThreadTime, GGameThreadTime;

namespace saattract
{
	constexpr float FadeIn = 1.0f, FadeOut = .7f, Hold = .4f, HoldMax = 2.f;   // 切镜：淡出、黑场（新视野的阴影页、贴图与光照头一秒要现生成，等帧时间平稳了再亮，最多 HoldMax）、淡入
	const FLinearColor Cyan(.2f, .9f, 1), Pink(1, .25f, .6f), Black(.004f, .006f, .012f);   // 与菜单、HUD 同一套颜色
	bool Flag(const TCHAR* N) { return FParse::Param(FCommandLine::Get(), N); }
	/** 只有下列 -SA 参数属于正常游玩；出现其他 -SA 参数就是自查，跳过片头 */
	bool Wanted()
	{
		if (Flag(TEXT("SAAttract")) || Flag(TEXT("SAAttractTest")) || Flag(TEXT("SAAttractAB")) || FCString::Stristr(FCommandLine::Get(), TEXT("-SAAttractShots=")) || FCString::Stristr(FCommandLine::Get(), TEXT("-SAAttractRun=")) || FCString::Stristr(FCommandLine::Get(), TEXT("-SAAttractLapse="))) return true;
		if (FSASettings::Auto() || !FApp::CanEverRender()) return false; TArray<FString> W; FString(FCommandLine::Get()).ParseIntoArrayWS(W);
		for (const FString& X : W) if (X.StartsWith(TEXT("-SA"))) { FString K = X.Mid(1), V; K.Split(TEXT("="), &K, &V); static const TSet<FString> Ok = { TEXT("SAMode"), TEXT("SACar"), TEXT("SAKit"), TEXT("SADrive"), TEXT("SARoute"), TEXT("SANight"), TEXT("SADusk"), TEXT("SASet"), TEXT("SANoTraffic"), TEXT("SACorridor"), TEXT("SANoTiles"), TEXT("SAWarm") }; if (!Ok.Contains(K)) return false; }
		return true;
	}
	/** 昼夜走速（小时/秒）：晨昏慢、正午与深夜快，一圈约 68 s。按时刻线性过渡，速度本身也不跳 */
	float Rate(float H)
	{
		static const float K[][2] = { { 0, .55f }, { 3, .55f }, { 5, .32f }, { 7, .28f }, { 9, .36f }, { 13, .48f }, { 16, .30f }, { 17.5f, .19f }, { 20, .21f }, { 21.5f, .40f }, { 24, .55f } };
		for (int32 I = 1; I < UE_ARRAY_COUNT(K); ++I) if (H <= K[I][0]) return FMath::Lerp(K[I - 1][1], K[I][1], (H - K[I - 1][0]) / (K[I][0] - K[I - 1][0])); return .55f;
	}
	/** 正式版：引擎启动时排进五千多个绘制管线在后台编译，首次运行（或更新系统、游戏后）要编几十秒，不等它就开场会一路卡顿。开发版与编辑器版不等，自查时加 -SAPsoWait */
	bool PsoWait()
	{
#if UE_BUILD_SHIPPING
		return true;
#else
		static const bool b = Flag(TEXT("SAPsoWait")); return b;
#endif
	}
	class FIn : public IInputProcessor
	{
	public:
		TWeakObjectPtr<USAAttract> M;
		virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}
		virtual bool HandleKeyDownEvent(FSlateApplication&, const FKeyEvent& E) override { return M.IsValid() && M->OnDown(E.GetKey(), E.IsRepeat(), E.IsCommandDown() || E.IsAltDown() || E.IsControlDown()); }
		virtual bool HandleKeyUpEvent(FSlateApplication&, const FKeyEvent& E) override { return M.IsValid() && M->OnUp(E.GetKey()); }
		virtual bool HandleAnalogInputEvent(FSlateApplication&, const FAnalogInputEvent& E) override { return M.IsValid() && M->OnAnalog(E.GetKey(), E.GetAnalogValue()); }
		virtual bool HandleMouseButtonDownEvent(FSlateApplication&, const FPointerEvent& E) override { return M.IsValid() && M->OnDown(E.GetEffectingButton(), false, false); }
		virtual bool HandleMouseButtonDoubleClickEvent(FSlateApplication&, const FPointerEvent& E) override { return M.IsValid() && M->OnDown(E.GetEffectingButton(), false, false); }
		virtual bool HandleMouseButtonUpEvent(FSlateApplication&, const FPointerEvent& E) override { return M.IsValid() && M->OnUp(E.GetEffectingButton()); }
		virtual const TCHAR* GetDebugName() const override { return TEXT("SAAttract"); }
	};
}

/** 片名层：左下角片名、一段轻轨线路（每站一个机位，列车随镜头前进）与提示；黑场也由它画 */
class SSATitle : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SSATitle) {} SLATE_END_ARGS()
	USAAttract* M = nullptr; void Construct(const FArguments&, USAAttract* InM) { M = InM; SetVisibility(EVisibility::HitTestInvisible); }
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }
	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& O, int32 L, const FWidgetStyle&, bool) const override
	{
		using namespace saattract; const FVector2f Z = FVector2f(G.GetLocalSize()); if (!M || !M->Font || Z.Y < 50 || M->State == USAAttract::EState::Off) return L;
		const float U = Z.X / Z.Y < 1.3f ? Z.X / 1404.f : Z.Y / 1080.f, W = Z.X / U, H = Z.Y / U, X0 = FMath::Max((W - 1640) * .5f, W < 1700 ? 64.f : 140.f); using S = USAAttract::EState;
		auto Geo = [&](float X, float Y, float Bw, float Bh) { return G.ToPaintGeometry(FVector2f(Bw * U, Bh * U), FSlateLayoutTransform(FVector2f(X * U, Y * U))); };
		auto Box = [&](float X, float Y, float Bw, float Bh, const FLinearColor& C, float R = 0) { const FSlateRoundedBoxBrush B(FLinearColor::White, R * U); FSlateDrawElement::MakeBox(O, ++L, Geo(X, Y, Bw, Bh), R > 0 ? static_cast<const FSlateBrush*>(&B) : FCoreStyle::Get().GetBrush("GenericWhiteBox"), ESlateDrawEffect::None, C); };
		auto Text = [&](const FString& T, float X, float Y, float Sz, const FLinearColor& C, float Al = 0)
		{
			const FSlateFontInfo F(M->Font, FMath::Max(Sz * U, 6.f), TEXT("Bold")); const FVector2f D = FVector2f(FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(T, F)) / U;
			FSlateDrawElement::MakeText(O, ++L, Geo(X - D.X * Al + 1.5f, Y - D.Y * .5f + 1.5f, D.X + 4, D.Y), T, F, ESlateDrawEffect::None, FLinearColor(0, 0, 0, C.A * .55f)); FSlateDrawElement::MakeText(O, ++L, Geo(X - D.X * Al, Y - D.Y * .5f, D.X + 4, D.Y), T, F, ESlateDrawEffect::None, C); return D.X;
		};
		const bool bLoad = M->State == S::Load; if (M->Veil > 0) Box(0, 0, W, H, Black.CopyWithNewOpacity(M->Veil)); const bool bTitle = bLoad || M->State == S::Show || M->State == S::Out; if (!bTitle || M->MenuOpen()) return L;
		const float A = M->State == S::Out ? 1 - M->Veil : 1.f, Yb = H - 252;
		if (!bLoad) { TArray<FSlateGradientStop> Gs; for (float K : { 0.f, .35f, .7f, 1.f }) Gs.Add(FSlateGradientStop(FVector2f(0, 460 * U * K), Black.CopyWithNewOpacity(.66f * A * K * K * (3 - 2 * K)))); FSlateDrawElement::MakeGradient(O, ++L, Geo(0, H - 460, W, 460), Gs, Orient_Horizontal); }
		Text(TEXT("速度觉醒"), X0 - 3, Yb, 66, FLinearColor(1, 1, 1, A)); Text(TEXT("重庆 · 李子坝"), X0 + 2, Yb + 66, 18, Cyan.CopyWithNewOpacity(A));
		const float Ly = Yb + 112, Lw = 330; Box(X0, Ly - 1.5f, Lw, 3, FLinearColor(1, 1, 1, .32f * A)); float K = M->Prog;
		if (!bLoad) { const int32 N = M->List.Num(); for (int32 I = 0; I < N; ++I) Box(X0 + Lw * I / FMath::Max(N - 1, 1) - 3.5f, Ly - 3.5f, 7, 7, FLinearColor(1, 1, 1, .75f * A), 3.5f); K = FMath::Min((M->At + M->Prog) / FMath::Max(N - 1, 1), 1.f); } else Box(X0, Ly - 1.5f, Lw * K, 3, Pink);
		Box(X0 + Lw * K - 15, Ly - 6, 30, 12, Pink.CopyWithNewOpacity(A), 6); const float Y = Yb + 168;
		if (bLoad) { const bool bPso = M->PsoSt == 1 && M->PsoMax > 300 && FPlatformTime::Seconds() - M->PsoT > 3; Text(bPso ? FString::Printf(TEXT("正在为这台电脑准备画面  %d%%"), FMath::Clamp(FMath::FloorToInt(M->Prog / .7f * 100), 0, 99)) : FString(TEXT("城市加载中")), X0 + 2, Y, 19, FLinearColor(.75f, .78f, .8f)); if (bPso) Text(TEXT("只在首次运行或更新后需要，之后启动会快很多"), X0 + 2, Y + 32, 15, FLinearColor(.75f, .78f, .8f, .7f)); return L; }
		const float Br = A * (.62f + .38f * FMath::Cos(M->ShowT * 2.4f)); Text(TEXT("Press any button"), X0 + 2 + Text(TEXT("按任意键开始"), X0 + 2, Y, 23, FLinearColor(1, 1, 1, Br)) + 22, Y + 2, 17, FLinearColor(.75f, .78f, .8f, Br));
		const float Kx = W - X0 - 96; Box(Kx - 10, Y - 15, 48, 30, FLinearColor(1, 1, 1, .14f * A)); Text(TEXT("Esc"), Kx + 14, Y, 14, FLinearColor(1, 1, 1, .85f * A), .5f); Text(TEXT("菜单"), Kx + 48, Y, 14, FLinearColor(.75f, .78f, .8f, .9f * A)); return L;
	}
};

// ---------------------------------------------------------------- 机位

void USAAttract::LoadList()
{
	auto Add = [this](const TCHAR* N, FVector A, FVector B, FVector La, FVector Lb, float Fov, float Dur, bool bCar = false, float Train = -1) { FSAShot S; S.Name = N; S.A = A; S.B = B; S.La = La; S.Lb = Lb; S.Fov = Fov; S.Dur = Dur; S.bCar = bCar; S.Train = Train; List.Add(S); };
	FString F; TArray<FString> L; if (FParse::Value(FCommandLine::Get(), TEXT("SAAttractCams="), F) && FFileHelper::LoadFileToStringArray(L, *F))
	{
		for (const FString& X : L) { TArray<FString> W; X.ParseIntoArrayWS(W); if (W.Num() < 15 || X.StartsWith(TEXT("#"))) continue; auto V = [&](int32 I) { return FVector(FCString::Atof(*W[I]), FCString::Atof(*W[I + 1]), FCString::Atof(*W[I + 2])); }; Add(*W[0], V(1), V(4), V(7), V(10), FCString::Atof(*W[13]), FCString::Atof(*W[14]), W[0].StartsWith(TEXT("car")), W.Num() > 15 ? FCString::Atof(*W[15]) : -1); }
		return;
	}
	Add(TEXT("station"), FVector(62, 178, 86), FVector(80, 148, 81), FVector(2, 10, 71), FVector(2, 10, 69), 48, 11, false, 14.5f);   // 列车进站，穿楼而过
	Add(TEXT("viaduct"), FVector(180, 300, 42), FVector(166, 280, 36), FVector(60, 150, 26), FVector(50, 150, 28), 60, 10, false, -1);   // 江岸高架
	Add(TEXT("night"), FVector(502.5, 214.7, 90.0), FVector(500.2, 212.8, 90.1), FVector(491.5, 205.6, 91.0), FVector(488.5, 202.6, 91.0), 66, 10, false, -1);   // 夜市店面
	Add(TEXT("ctmring"), FVector(-1010, 60, 95), FVector(-1030, 40, 100), FVector(-1121, 184, 98), FVector(-1121, 184, 98), 62, 10, false, -1);   // 朝天门塔群与盘旋匝道
	Add(TEXT("winding"), FVector(380, 60, 178), FVector(350, 65, 180), FVector(340, -70, 136), FVector(340, -70, 136), 56, 10, false, -1);   // 盘山路
	Add(TEXT("railin"), FVector(104, 141, 70), FVector(96, 128, 70.5), FVector(0, 0, 66), FVector(0, 0, 67), 54, 10, false, 16);   // 列车从镜头下方驶入楼体
	Add(TEXT("bridge"), FVector(-80, -40, 75), FVector(-110, 0, 78), FVector(-420, 480, 75), FVector(-430, 470, 75), 55, 10, false, -1);   // 大桥与对岸天际线
	Add(TEXT("shore"), FVector(60, 330, 9), FVector(40, 345, 10), FVector(-60, 120, 45), FVector(-70, 110, 46), 55, 10, false, -1);   // 贴着江面看滨江环桥
	Add(TEXT("car"), FVector(32, 6.4, 0.8), FVector(52, 6.1, 1.0), FVector(0.3, 0, 0.55), FVector(0.3, 0, 0.6), 40, 9, true, -1);   // 玩家车特写
}

void USAAttract::View(int32 I, float U, FVector& P, FRotator& R) const
{
	const FSAShot& S = List[I]; FVector L = FMath::Lerp(S.La, S.Lb, double(U));
	if (S.bCar) { const FVector C = FMath::Lerp(S.A, S.B, double(U)); const FTransform X(FRotator(0, Park.Rotator().Yaw, 0), Park.GetLocation()); L = X.TransformPosition(L * 100); P = L + FRotator(0, Park.Rotator().Yaw + C.X, 0).Vector() * C.Y * 100; P.Z = X.GetLocation().Z + C.Z * 100; }
	else { P = FMath::Lerp(S.A, S.B, double(U)) * FVector(100, -100, 100); L *= FVector(100, -100, 100); } R = (L - P).Rotation();
}
void USAAttract::Put(int32 I, float U, bool bCut)
{
	APlayerController* PC = Player(); if (!Cam || !List.IsValidIndex(I)) return; FVector P; FRotator R; View(I, U, P, R); Cam->SetActorLocationAndRotation(P, R); UCameraComponent* C = Cam->GetCameraComponent(); C->SetFieldOfView(List[I].Fov); auto& S = C->PostProcessSettings; const bool bDof = List[I].bCar;
	S.bOverride_DepthOfFieldFstop = S.bOverride_DepthOfFieldFocalDistance = S.bOverride_DepthOfFieldSensorWidth = bDof; S.DepthOfFieldFstop = 2.8f; S.DepthOfFieldSensorWidth = 36; S.DepthOfFieldFocalDistance = FVector::Dist(P, Park.GetLocation()) - 120; if (PC && PC->GetViewTarget() != Cam) PC->SetViewTarget(Cam); if (bCut && PC && PC->PlayerCameraManager) PC->PlayerCameraManager->SetGameCameraCutThisFrame();
}
/** 预载机位 I（每帧调用）：把它报成关注点，周围提前换好全细节；贴图只催一次。镜头与玩家车本来就在关注之列 */
void USAAttract::Aim(int32 I) { ASACity* C = City(); if (!C) return; FVector P; FRotator R; View(I, 0, P, R); C->Focus(P); if (Aimed == I) return; Aimed = I; for (float U : { 0.f, 1.f }) { View(I, U, P, R); IStreamingManager::Get().AddViewLocation(P, 1.f, false, 14.f); } }
bool USAAttract::Blocked(const FVector& P) const { const ASAGameMode* G = Game(); return G && G->Car && (G->Car->Inside(P, 25) || G->Car->InOwn(P, 25)); }

// ---------------------------------------------------------------- 流程

bool USAAttract::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && Super::ShouldCreateSubsystem(Outer); }
ASAGameMode* USAAttract::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
APlayerController* USAAttract::Player() const { return GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr; }
ASACity* USAAttract::City() const { TActorIterator<ASACity> I(GetWorld()); return I ? *I : nullptr; }
bool USAAttract::MenuOpen() const { return FSASettings::Get().bMenuOpen; }
void USAAttract::ShowHud(bool b) { if (APlayerController* PC = Player(); PC && PC->GetHUD()) PC->GetHUD()->bShowHUD = b; }

void USAAttract::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!FSlateApplication::IsInitialized() || !Game() || !City() || sashell::Broken() /* 数据不全：只留错误页 */ || (FSASettings::Auto() && !saattract::Wanted())) return;
	Font = LoadObject<UFont>(nullptr, TEXT("/Engine/EngineFonts/Roboto.Roboto")); LoadList(); const TCHAR* C = FCommandLine::Get(); FParse::Value(C, TEXT("SAAttractShots="), ShotDir); FParse::Value(C, TEXT("SAAttractLapse="), LapseDir); FParse::Value(C, TEXT("SAAttractRun="), RunFor); bTest = saattract::Flag(TEXT("SAAttractTest"));
	const TSharedRef<saattract::FIn> P = MakeShared<saattract::FIn>(); P->M = this; In = P; FSlateApplication::Get().RegisterInputPreProcessor(In, 0);   // 排在菜单之前
	if (!saattract::Wanted()) return; State = EState::Load; Veil = 1; T0 = FPlatformTime::Seconds(); Game()->bAttract = true; Begin();
}
void USAAttract::Deinitialize()
{
	if (Ui) { if (UGameViewportClient* V = GetWorld() ? GetWorld()->GetGameViewport() : nullptr) V->RemoveViewportWidgetContent(Ui.ToSharedRef()); Ui.Reset(); } if (In && FSlateApplication::IsInitialized()) FSlateApplication::Get().UnregisterInputPreProcessor(In); In.Reset(); Super::Deinitialize();
}
void USAAttract::Begin()
{
	if (!Ui) { Ui = SNew(SSATitle, this); if (UGameViewportClient* V = GetWorld()->GetGameViewport()) V->AddViewportWidgetContent(Ui.ToSharedRef(), 50); }
	Aimed = -1; if (ASACity* C = City()) C->bKeepPop = true; if (!Cam) { Cam = GetWorld()->SpawnActor<ACameraActor>(); Cam->GetCameraComponent()->bConstrainAspectRatio = false; }
}
/** 切回车后（在全黑时调用）：恢复玩家选的时段；车若被车流碰过就重新放好 */
void USAAttract::End()
{
	ASAGameMode* G = Game(); APlayerController* PC = Player(); ASACity* C = City(); if (!G || !G->Car || !PC) return; const bool bReset = G->bAttract && !G->Car->bGarage && (FVector::Dist(G->Car->GetActorLocation(), Park.GetLocation()) > 5 || G->Car->Chassis->Dents.Num()); G->bAttract = false; if (bReset) G->ResetCar();
	if (C) { C->bRush = true; C->bKeepPop = false; C->SetTime(ESATime(G->TimeMode)); } G->Car->SetLamps(G->TimeMode > 0); LampK = -1; PC->SetViewTarget(G->Car); PC->FlushPressedKeys(); PC->SetInputMode(FInputModeGameOnly()); ShowHud(true); UE_LOG(LogTemp, Display, TEXT("SA_ATT 进入驾驶 时段 %d 车位%s"), G->TimeMode, bReset ? TEXT("重新放置") : TEXT("未动"));
}
void USAAttract::Back()
{
	ASAGameMode* G = Game(); if (State != EState::Off || !In || !G || !G->Car || !G->bPlaced) return; if (G->Car->bGarage) G->CloseGarage(); Begin(); G->Car->bViewLock = true; if (APlayerController* PC = Player()) PC->FlushPressedKeys(); State = EState::Leave; Veil = 0; T = 0;
}
void USAAttract::Next() { At = (At + 1) % List.Num(); T = Prog = 0; bCutEarly = false; if (ASACity* C = City(); C && List[At].Train >= 0) C->TrainCue(List[At].Train + saattract::Hold); Put(At, 0, true); Fr = 0; }
/** 黑场满 Hold 秒后，连续 8 帧都不超过 45 ms 才算画面备好 */
bool USAAttract::Settled()
{
	const double N = FPlatformTime::Seconds(); const float F = float(N - Real); if (Real <= 0 || F > 1) Dark = 0, Calm = 0; else { Dark += F; Calm = F < .045f ? Calm + 1 : 0; } Real = N; if (Dark < saattract::HoldMax && (Dark < saattract::Hold || Calm < 8)) return false;
	Real = 0; if (ASACity* C = City(); C && List[At].Train >= 0) C->TrainCue(List[At].Train); return true;
}
void USAAttract::Clock(float Dt) { Hour += Dt * saattract::Rate(Hour); if (Hour >= 24) Hour -= 24; if (ASACity* C = City()) C->SetHour(Hour); Lamps(); }
void USAAttract::Lamps() { ASAGameMode* G = Game(); const ASACity* C = City(); if (!G || !G->Car || !C || FMath::IsNearlyEqual(LampK, C->LampF, .004f)) return; LampK = C->LampF; G->Car->SetLamps(LampK > .02f, LampK); }

/** 黑幕后面把每个机位的昼、夜各画几帧：分块、贴图、管线都在这里备好，正式播放时就不会现编译 */
void USAAttract::Warm(float Dt)
{
	if (PsoSt == 1)   // 编译期间不画场景，处理器全留给编译；最多等 4 分钟，超时照常开场，剩下的转后台
	{
		const int32 Left = FShaderPipelineCache::NumPrecompilesRemaining(); const double Sec = FPlatformTime::Seconds() - PsoT; PsoMax = FMath::Max(PsoMax, Left); Prog = FMath::Max(Prog, .7f * (1 - float(Left) / FMath::Max(PsoMax, 1)));
#if !UE_BUILD_SHIPPING
		static FString Pic; static const bool bPic = FParse::Value(FCommandLine::Get(), TEXT("SAPsoShot="), Pic); static bool bTook = false; if (bPic && !bTook && Sec > 6) { bTook = true; FScreenshotRequest::RequestScreenshot(Pic, true, false); }   // 离屏拍加载画面，配 -SAPsoWait
#endif
		if (Left > 0 && Sec < 240) return; PsoSt = 2; GetWorld()->GetGameViewport()->bDisableWorldRendering = false; UE_LOG(LogTemp, Display, TEXT("SA_PSO 编译完成 用时 %.1f s 最多 %d 剩余 %d"), Sec, PsoMax, Left);
	}
	ASAGameMode* G = Game(); ASACity* C = City(); if (!G || !G->Car || !C || !G->bPlaced || G->WarmAt >= 0 || GetWorld()->GetGameViewport()->bDisableWorldRendering /* 开场头十几帧不画场景 */) { ShowHud(true); return; }
	if (WarmN == 0 && WarmF == 0) { Park = G->Car->GetActorTransform(); G->Car->bViewLock = true; ShowHud(false); Player()->FlushPressedKeys(); C->bRush = true; if (PsoSt == 0 && saattract::PsoWait()) { PsoSt = 1; PsoT = FPlatformTime::Seconds(); GetWorld()->GetGameViewport()->bDisableWorldRendering = true; return; } }
	const int32 N = List.Num(); if (WarmN < N)
	{
		if (WarmF == 0) { Aim(WarmN); Put(WarmN, .5f, true); C->SetHour(22); Lamps(); } if (WarmF > 0 && WarmF < 4 && !C->Ready(Cam->GetActorLocation()) && FPlatformTime::Seconds() - T0 < 60) WarmF = 1; if (++WarmF == 6) { C->SetHour(14); Lamps(); } if (WarmF >= 9) { for (int32 I = 0; I <= 40; ++I) { FVector P; FRotator R; View(WarmN, I / 40.f, P, R); if (Blocked(P)) UE_LOG(LogTemp, Warning, TEXT("SA_ATT 机位 %s 在 %.2f 处进入物体"), *List[WarmN].Name, I / 40.f); } ++WarmN; WarmF = 0; }
		const float P0 = PsoSt == 2 ? .7f : 0.f; Prog = FMath::Max(Prog, P0 + (1 - P0) * (WarmN + .5f) / (N + 1)); return;
	}
	if (WarmF++ == 0) { Aim(0); At = N - 1; Next(); C->SetHour(Hour); Lamps(); } if (G->Car->Warm >= 0 || WarmF < 20 || !C->Ready(Cam->GetActorLocation())) return;
	if (PsoSt == 2) { if (FShaderPipelineCache::NumPrecompilesRemaining() > 0 && WarmF < 600) return; PsoSt = 3; }   // 走机位时新读进来的材质也编完再亮
	UE_LOG(LogTemp, Display, TEXT("SA_ATT 预热完成 用时 %.1f s 机位 %d"), FPlatformTime::Seconds() - T0, N); State = EState::Show; T = -saattract::Hold; Real = 0; Prog = ShowT = 0; Last = 0; C->bRush = false; if (List[At].Train >= 0) C->TrainCue(List[At].Train + saattract::Hold); Aim((At + 1) % N); RunT = FPlatformTime::Seconds(); (void)Dt;
}

void USAAttract::Tick(float Dt)
{
	using namespace saattract; Super::Tick(Dt); FSAStream::Get().bHold = State == EState::Show && Veil < 1; if (State == EState::Off && !bTest) return; ASAGameMode* G = Game(); ASACity* C = City(); if (!G || !C) return; if (bTest) Test(Dt); if (GetWorld()->IsPaused()) { Last = 0; return; }
	Dt = FMath::Min(Dt, .1f); T += Dt;
	switch (State)
	{
	case EState::Load: Warm(Dt); return;
	case EState::Show:
	{
		if (!G->bAttract) { End(); G->Car->bViewLock = false; State = EState::Off; Veil = 0; return; }   // 从菜单直接重置或进车库
		if (!ShotDir.IsEmpty() && Capture()) return; if (!LapseDir.IsEmpty() && Lapse()) return; Stat(); static const bool bStill = Flag(TEXT("SAAttractStill")); if (bStill) { Veil = 0; return; } 
		// -SAAttractAB：每个机位 5 s，三种做法轮换，在同一负载下比较昼夜连续变化的开销
		static const bool bAB = Flag(TEXT("SAAttractAB")); static int32 Ab = -1, Seen = -1, Cnt = 0; static TArray<float> Af[3], Ag[3]; if (bAB) { static bool b = false; if (!b) { b = true; for (FSAShot& X : List) X.Dur = 5; } if (Seen != At) { Seen = At; Ab = (Cnt + Cnt / 9) % 3; ++Cnt; if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Shadow.Virtual.ResolutionLodBiasDirectional"))) V->Set(Ab == 2 ? 1.5f : .5f, ECVF_SetByCode); } if (T > .3f && Ft.Num()) { Af[Ab].Add(Ft.Last()); Ag[Ab].Add(FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles())); }
			if (Cnt >= 27) { for (int32 K = 0; K < 3; ++K) { auto& A = Af[K]; auto& G2 = Ag[K]; A.Sort(); G2.Sort(); int32 N5 = 0; for (float X : A) N5 += X > 50; UE_LOG(LogTemp, Display, TEXT("SA_ATT AB %d 帧 %d 中位 %.1f P95 %.1f P99 %.1f 超50ms %.2f%% GPU 中位 %.1f P95 %.1f"), K, A.Num(), A[A.Num() / 2], A[A.Num() * 95 / 100], A[A.Num() * 99 / 100], 100.f * N5 / A.Num(), G2[G2.Num() / 2], G2[G2.Num() * 95 / 100]); } FPlatformMisc::RequestExit(false); Cnt = -999; } }
		const FSAShot& S = List[At]; ShowT += Dt; if (Ab != 1) Clock(Dt); if (T < 0 || Real > 0) T = Settled() ? 0.f : -.01f; Prog = FMath::Clamp(T / S.Dur, 0.f, 1.f); Put(At, Prog, false); const int32 Nx = (At + 1) % List.Num(); if (T > FadeIn) Aim(Nx);
		if (T > FadeIn && ++Fr % 5 == 0 && !bCutEarly && Blocked(Cam->GetActorLocation())) { bCutEarly = true; T = FMath::Max(T, S.Dur - FadeOut); ++Bad; UE_LOG(LogTemp, Display, TEXT("SA_ATT 机位 %s 在 %.2f 处被挡，提前切走"), *S.Name, Prog); }
		Veil = T < 0 ? 1.f : FMath::Clamp(FMath::Max(1 - T / FadeIn, (T - S.Dur + FadeOut) / FadeOut), 0.f, 1.f); Veil = Veil * Veil * (3 - 2 * Veil);
		if (T >= S.Dur) { FVector P; FRotator R; View(Nx, 0, P, R); if (!C->Ready(P)) { C->bRush = true; if (T < S.Dur + 4) return; UE_LOG(LogTemp, Display, TEXT("SA_ATT 机位 %s 预载未完"), *List[Nx].Name); } C->bRush = false; Next(); T = -Hold; Real = 0; } return;
	}
	case EState::Out: Veil = FMath::Min(Veil + Dt / .3f, 1.f); Clock(Dt); if (Veil >= 1) { End(); State = EState::Dark; T = 0; } return;
	case EState::Dark: if (T > .4f && (C->Ready(G->Car->GetActorLocation()) || T > 4)) { C->bRush = false; State = EState::In; T = 0; } return;
	case EState::In: Veil = FMath::SmoothStep(0.f, 1.f, 1 - T / .55f); if (T > .15f) G->Car->bViewLock = false; if (T >= .55f) { Veil = 0; State = EState::Off; } return;
	case EState::Leave: Veil = FMath::Min(Veil + Dt / .35f, 1.f); if (Veil >= 1) { G->ResetCar(); G->bAttract = true; Park = G->Car->GetActorTransform(); ShowHud(false); C->bRush = true; Aim((At + 1) % List.Num()); Next(); ShowT = 0; T = 0; State = EState::Rise; } return;
	case EState::Rise: Clock(Dt); Put(At, 0, false); if (T > .8f && (C->Ready(Cam->GetActorLocation()) || T > 6)) { C->bRush = false; if (List[At].Train >= 0) C->TrainCue(List[At].Train + Hold); T = -Hold; Real = 0; Last = 0; State = EState::Show; Aim((At + 1) % List.Num()); } return;   // 黑场中等第一个机位就绪
	default: return;
	}
}

// ---------------------------------------------------------------- 输入

bool USAAttract::OnDown(const FKey& K, bool bRepeat, bool bCombo)
{
	if (const UGameViewportClient* V = GetWorld()->GetGameViewport(); V && V->ViewportConsole && V->ViewportConsole->ConsoleActive()) return false;
	const bool bLive = State == EState::Show, bCover = State == EState::Load || State == EState::Out || State == EState::Dark || State == EState::Leave || State == EState::Rise; if (MenuOpen() || (!bLive && !bCover)) { if (bRepeat) return Held.Contains(K); Held.Remove(K); return false; }   // 进入时按着的键，没松开之前的连发都不算
	if (K == EKeys::LeftCommand || K == EKeys::RightCommand || K == EKeys::LeftAlt || K == EKeys::RightAlt || K == EKeys::Tilde || (bCombo && !K.IsModifierKey() && !K.IsGamepadKey() && !K.IsMouseButton())) return false;   // Cmd+Q、切窗口交给系统
	if (!bTest && (!FSlateApplication::Get().IsActive() || !ShotDir.IsEmpty() || !LapseDir.IsEmpty() || RunFor > 0)) return true;   // macOS 会把别的应用里按下的 Shift 等修饰键也报进来：窗口不在前台不算
	if (K == EKeys::Escape && bLive) return false; Held.Add(K); if (bRepeat || !bLive) return true;   // Esc：按惯例打开菜单（里面有设置与退出），由菜单处理
	State = EState::Out; UE_LOG(LogTemp, Display, TEXT("SA_ATT 按键 %s"), *K.ToString()); return true;
}
bool USAAttract::OnAnalog(const FKey& K, float V)
{
	if (MenuOpen()) return false; if (State != EState::Off && State != EState::In) { if (FMath::Abs(V) > .2f) AnaHeld.Add(K); return true; }
	if (!AnaHeld.Contains(K)) return false; if (FMath::Abs(V) > .1f) return true; AnaHeld.Remove(K); return false;
}

// ---------------------------------------------------------------- 自查

void USAAttract::Stat()
{
	const double N = FPlatformTime::Seconds(); if (Last > 0) { const float F = float(N - Last) * 1000; Ft.Add(F); if (F > 50) { ++Hitch; HitchLit += Veil < .98f; UE_LOG(LogTemp, Display, TEXT("SA_ATT 卡顿%s %.0f ms 机位 %s 第 %.2f s 时刻 %.1f 游戏线程 %.0f 渲染线程 %.0f"), Veil < .98f ? TEXT("") : TEXT("(黑场)"), F, *List[At].Name, T, Hour, FPlatformTime::ToMilliseconds(GGameThreadTime), FPlatformTime::ToMilliseconds(GRenderThreadTime)); } } Last = N;
	if (RunFor > 0 && N - RunT > RunFor) { TArray<float> A = Ft; A.Sort(); float S = 0; for (float X : A) S += X; UE_LOG(LogTemp, Display, TEXT("SA_ATT 结束 %.0f s 帧 %d 平均 %.1f ms 中位 %.1f P95 %.1f P99 %.1f 最大 %.1f 超 50 ms %d 次（黑场外 %d 次）被挡 %d 次 车位移 %.2f cm 高度 %.2f cm 内存 %.0f MB"), N - RunT, A.Num(), S / A.Num(), A[A.Num() / 2], A[A.Num() * 95 / 100], A[A.Num() * 99 / 100], A.Last(), Hitch, HitchLit, Bad, FVector::Dist2D(Game()->Car->GetActorLocation(), Park.GetLocation()), Game()->Car->GetActorLocation().Z - Park.GetLocation().Z, FPlatformMemory::GetStats().UsedPhysical / 1048576.0); FPlatformMisc::RequestExit(false); RunFor = 0; }
}

/** 每机位：中段晨、昼、昏、夜各一张，起止两张（黄昏），最后两张带片名 */
bool USAAttract::Capture()
{
	static int32 I = 0, K = 0, F = -1; struct FQ { const TCHAR* N; float H, U; }; static const FQ Q[] = { { TEXT("1晨"), 6.7f, .5f }, { TEXT("2昼"), 13, .5f }, { TEXT("3昏"), 18.1f, .5f }, { TEXT("4夜"), 22, .5f }, { TEXT("5起"), 18.1f, .04f }, { TEXT("6止"), 18.1f, .96f } }; constexpr int32 Nq = UE_ARRAY_COUNT(Q); ASACity* C = City(); const int32 N = List.Num(); static const bool bQuick = saattract::Flag(TEXT("SAAttractQuick"));
	if (I >= N) { if (F++ > 5) { FPlatformMisc::RequestExit(false); } return true; }
	const int32 Wait = K == 0 ? 90 : 50;
	if (F < 0) { if (K == 0) { At = I; Aim(I); C->bRush = true; } Put(I, Q[K].U, K == 0); C->SetHour(Q[K].H); Lamps(); F = 0; } if (K == 0 && F == 1 && !C->Ready(Cam->GetActorLocation())) F = 0; if (F == 1 && List[I].Train >= 0) C->TrainCue(List[I].Train - Q[K].U * List[I].Dur + Wait / 30.f);   // 配合 -benchmark -fps=30，列车位置与正式播放一致
	 Veil = 0; Prog = Q[K].U; ShowT = 0; ++F;
	const bool bUi = !bQuick && (I == 0 || I == N - 1) && K == 3; if (F == Wait) FScreenshotRequest::RequestScreenshot(ShotDir / FString::Printf(TEXT("%d%s_%s.png"), I + 1, *List[I].Name, Q[K].N), false, false); if (bUi && F == Wait + 4) FScreenshotRequest::RequestScreenshot(ShotDir / FString::Printf(TEXT("片名_%d.png"), I + 1), true, false);
	if (F > Wait + (bUi ? 8 : 3)) { F = -1; do ++K; while (bQuick && K < Nq && K != 2 && K != 3); if (K >= Nq) { K = 0; ++I; if (I >= N) F = 0; } } return true;
}
/** 第 -SAAttractAt 个机位不动，拍一整圈昼夜（配合 -benchmark -fps=30），每 0.5 s 一张，检查有无跳变 */
bool USAAttract::Lapse()
{
	static int32 F = 0; static float Sum = 0; if (F == 0) { int32 I = 0; FParse::Value(FCommandLine::Get(), TEXT("SAAttractAt="), I); At = I; Aim(At); City()->bRush = true; } Veil = 0; Put(At, .5f, F == 0); if (++F < 90) { City()->SetHour(Hour); return true; } const float H0 = Hour, D = GetWorld()->GetDeltaSeconds(); Clock(D); Sum += D * saattract::Rate(H0);
	if (F % 15 == 0) { FScreenshotRequest::RequestScreenshot(LapseDir / FString::Printf(TEXT("%04d_%05.2f.png"), F, Hour), false, false); } if (Sum > 24) { UE_LOG(LogTemp, Display, TEXT("SA_ATT 昼夜一圈 %.1f s"), (F - 90) * D); FPlatformMisc::RequestExit(false); LapseDir.Reset(); } return true;
}

/** 全部经 FSlateApplication 发真实事件：按住 W、鼠标、手柄键、手柄扳机、Esc 菜单、返回片头 */
void USAAttract::Test(float)
{
	const double N = FPlatformTime::Seconds(); ASAGameMode* G = Game(); if (State == EState::Load || N < StepT || !G->Car) return; FSlateApplication& A = FSlateApplication::Get(); ASACar* Car = G->Car; auto& Cmd = Car->Chassis->Cmd; static float Z0 = 0, Dz = 0; static FVector P0; static bool bWatch = false; static int32 NBad = 0;
	auto Dn = [&](const FKey& K, bool r = false) { A.ProcessKeyDownEvent(FKeyEvent(K, FModifierKeysState(), 0, r, 0, 0)); }; auto Up = [&](const FKey& K) { A.ProcessKeyUpEvent(FKeyEvent(K, FModifierKeysState(), 0, false, 0, 0)); }; auto Tap = [&](const FKey& K, int32 M = 1) { while (M-- > 0) { Dn(K); Up(K); } }; auto Ana = [&](float V) { A.ProcessAnalogInputEvent(FAnalogInputEvent(EKeys::Gamepad_RightTriggerAxis, FModifierKeysState(), 0, false, 0, 0, V)); };
	auto Ck = [&](const TCHAR* S, bool b) { NBad += !b; const TCHAR* R = b ? TEXT("通过") : TEXT("失败"); UE_LOG(LogTemp, Display, TEXT("SA_ATT_T %s %s（油门 %.2f/%.2f 手刹 %d 车速 %.2f 高度变化 %.2f cm 平移 %.2f cm）"), R, S, Cmd.KeyThrottle, Cmd.PadThrottle, Cmd.bHand, Car->Kmh(), Dz, FVector::Dist2D(Car->GetActorLocation(), P0)); }; auto Wait = [&](double D) { StepT = N + D; ++Step; };
	if (bWatch) { Dz = FMath::Max(Dz, float(FMath::Abs(Car->GetActorLocation().Z - Z0))); if (Dz < 1 && Step > 1 && (Cmd.KeyThrottle > 0 || Cmd.PadThrottle > 0)) { bWatch = false; Ck(TEXT("观察期内出现驾驶输入"), false); } }
	auto Watch = [&] { bWatch = true; P0 = Car->GetActorLocation(); Z0 = P0.Z; Dz = 0; }; auto Still = [&](const TCHAR* S) { Ck(S, State == EState::Off && !G->bAttract && !Car->bViewLock && Dz < 1 && Car->bParked && Cmd.bHand && FMath::Abs(Car->Kmh()) < .2f && Cmd.KeyThrottle == 0 && Cmd.PadThrottle == 0 && FVector::Dist2D(Car->GetActorLocation(), P0) < 2); };
	APlayerController* PC = Player(); auto Click = [&](bool b) { const FVector2f P(400, 300); const FPointerEvent E(0u, P, P, b ? TSet<FKey>{ EKeys::LeftMouseButton } : TSet<FKey>(), EKeys::LeftMouseButton, 0, FModifierKeysState()); if (b) A.ProcessMouseButtonDownEvent(nullptr, E); else A.ProcessMouseButtonUpEvent(E); };
	switch (Step)
	{
	case 0: A.SetAllUserFocusToGameViewport(); Watch(); Ck(TEXT("片头中车静止且拉手刹"), State == EState::Show && G->bAttract && Car->bParked && Cmd.bHand && PC->GetViewTarget() != Car && !PC->GetHUD()->bShowHUD); Wait(2); break;
	case 1: Dn(EKeys::W); Ck(TEXT("W 触发进入"), State == EState::Out); Wait(.1); break;
	case 2: if (State != EState::Off) { Dn(EKeys::W, true); return; } Dn(EKeys::W, true); Ck(TEXT("时段恢复为玩家所选"), City()->Hour == (G->TimeMode == 0 ? 14 : G->TimeMode == 1 ? 18 : 22) && PC->GetHUD()->bShowHUD && PC->GetViewTarget() == Car); Wait(1.5); break;
	case 3: Dn(EKeys::W, true); Ck(TEXT("W 仍按住不算油门"), !PC->IsInputKeyDown(EKeys::W)); Still(TEXT("进入后静止、手刹、高度不变")); Up(EKeys::W); Wait(.5); break;
	case 4: Still(TEXT("松开 W 仍静止")); bWatch = false; Dn(EKeys::W); Wait(1.5); break;
	case 5: Ck(TEXT("再次按 W 才起步"), Car->Kmh() > 5 && Cmd.KeyThrottle == 1 && !Car->bParked); Up(EKeys::W); Tap(EKeys::Escape); Wait(.3); break;
	case 6: Ck(TEXT("Esc 打开菜单"), MenuOpen()); Tap(EKeys::Down, USAMenu::RowOf(TEXT("返回片头"))); Tap(EKeys::Enter); Ck(TEXT("选“返回片头”"), State == EState::Leave && !MenuOpen()); Wait(3); break;
	case 7: if ((State == EState::Leave || State == EState::Rise) && N < StepT + 6) return; Watch(); Ck(TEXT("已回到片头"), State == EState::Show && G->bAttract && Car->bParked && FMath::Abs(Car->Kmh()) < .2f); Tap(EKeys::Escape); Ck(TEXT("片头中 Esc 打开菜单而不进入"), MenuOpen() && State == EState::Show); Wait(.5); break;
	case 8: Tap(EKeys::Escape); Ck(TEXT("Esc 关菜单仍在片头"), !MenuOpen() && State == EState::Show && !PC->GetHUD()->bShowHUD); Wait(.3); break;
	case 9: Click(true); Ck(TEXT("鼠标触发进入"), State == EState::Out); Wait(.2); break;
	case 10: if (State != EState::Off) return; Click(false); Wait(1); break;
	case 11: Still(TEXT("鼠标进入后静止")); bWatch = false; Back(); Wait(2.5); break;
	case 12: if ((State == EState::Leave || State == EState::Rise) && N < StepT + 6) return; Watch(); Dn(EKeys::Gamepad_RightTrigger); Ana(1); Ck(TEXT("手柄扳机触发进入"), State == EState::Out); Wait(.1); break;
	case 13: Ana(1); if (State != EState::Off) return; Wait(1); break;
	case 14: Ana(1); Still(TEXT("扳机仍踩着不算油门")); Up(EKeys::Gamepad_RightTrigger); Ana(0); Wait(.3); break;
	case 15: Still(TEXT("松开扳机仍静止")); bWatch = false; Ana(1); Wait(.4); break;
	case 16: Ck(TEXT("再次踩扳机有油门"), Cmd.PadThrottle > .9f); Ana(0); Back(); Wait(2.5); break;
	case 17: Watch(); Dn(EKeys::Gamepad_FaceButton_Bottom); Up(EKeys::Gamepad_FaceButton_Bottom); Ck(TEXT("手柄 A 触发进入"), State == EState::Out); Wait(.2); break;
	case 18: if (State != EState::Off) return; Wait(.6); break;
	case 19: Still(TEXT("手柄 A 进入后静止")); bWatch = false; Back(); Wait(2.5); break;
	case 20: Tap(EKeys::Escape); Tap(EKeys::Down, 2); Tap(EKeys::Enter); Wait(.6); break;
	case 21: Ck(TEXT("片头菜单直接进车库"), Car->bGarage && !G->bAttract && State == EState::Off && PC->GetViewTarget() == Car && Veil == 0); Tap(EKeys::Escape); Wait(.6); break;
	case 22: Ck(TEXT("出车库后可正常驾驶"), !Car->bGarage && !Car->bViewLock && !MenuOpen()); UE_LOG(LogTemp, Display, TEXT("SA_ATT_T 结束 失败 %d 项"), NBad); FPlatformMisc::RequestExit(false); bTest = false; break;
	}
}
