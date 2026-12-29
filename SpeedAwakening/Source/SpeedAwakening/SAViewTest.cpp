#include "SAViewTest.h"
#include "SACar.h"
#include "SAGarage.h"
#include "SAGameMode.h"
#include "SASettings.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Slate/SceneViewport.h"
#include "UnrealClient.h"

static bool Has(const TCHAR* K) { return FParse::Param(FCommandLine::Get(), K); }
bool USAViewTest::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && (Has(TEXT("SAViewTest")) || Has(TEXT("SACamLook")) || Has(TEXT("SAViewShot"))) && Super::ShouldCreateSubsystem(Outer); }
void USAViewTest::Ck(const FString& N, bool b) { ++Num; Bad += !b; UE_LOG(LogTemp, Display, TEXT("SA_VIEW %s %s"), b ? TEXT("通过") : TEXT("失败"), *N); }
/** 无渲染时视口尺寸为 0，引擎的 FSceneViewport 会丢掉键盘与鼠标事件（手势、摇杆不丢），只好在它之后补送 */
void USAViewTest::Key(const FKey& K, bool b)
{
	FSlateApplication& S = FSlateApplication::Get(); const FKeyEvent E(K, FModifierKeysState(), 0, false, 0, 0); const bool bM = FSASettings::Get().bMenuOpen; if (b) S.ProcessKeyDownEvent(E); else S.ProcessKeyUpEvent(E);
	if (bRaw && !(b && (bM || FSASettings::Get().bMenuOpen))) PC->InputKey(FInputKeyEventArgs::CreateSimulated(K, b ? IE_Pressed : IE_Released, b ? 1.f : 0.f));
}
void USAViewTest::Tap(const FKey& K) { Key(K, true); Key(K, false); }
void USAViewTest::Stick(float X, float Y) { StX = X; StY = Y; }
/** 手柄驱动每帧每轴至多报一次；同一帧发两次会被引擎相加 */
void USAViewTest::SendStick()
{
	if (StX == 0 && StY == 0 && StX0 == 0 && StY0 == 0) return; StX0 = StX; StY0 = StY; FSlateApplication& S = FSlateApplication::Get();
	S.ProcessAnalogInputEvent(FAnalogInputEvent(EKeys::Gamepad_RightX, FModifierKeysState(), 0, false, 0, 0, StX)); S.ProcessAnalogInputEvent(FAnalogInputEvent(EKeys::Gamepad_RightY, FModifierKeysState(), 0, false, 0, 0, StY));
}
void USAViewTest::Mouse(int32 X, int32 Y) { FSlateApplication::Get().OnRawMouseMove(X, Y); if (bRaw && !FSASettings::Get().bMenuOpen) for (int32 I = 0; I < 2; ++I) PC->InputKey(FInputKeyEventArgs(nullptr, FInputDeviceId::CreateFromInternalId(0), I ? EKeys::MouseY : EKeys::MouseX, I ? -Y : X, FApp::GetDeltaTime(), 1, 0)); }   // FMacApplication 与 GCMouse 在高精度模式下调用的同一个入口
void USAViewTest::Swipe(float X, float Y, bool bNat) { FSlateApplication::Get().OnTouchGesture(EGestureEvent::Scroll, FVector2D(X, Y), Y / 10, bNat); }   // FMacApplication::ProcessScrollWheelEvent 对触控板滑动的调用

/** Sec 为进入本段后的秒数。记录开始回正与回到 0 的时刻、反向过冲、单调性 */
void USAViewTest::Watch(float Sec)
{
	const float D = FMath::Abs(Yaw); if (Sec < .045f && D > FMath::Abs(YOff)) YOff = Prev = Yaw;   // 事件到画面有两帧以内的延迟
	if (Tb < 0 && D < FMath::Abs(YOff) - .02f) Tb = Sec; if (Te < 0 && D < .05f) Te = Sec; if (Yaw * YOff < 0) Ov = FMath::Max(Ov, D); if (D > FMath::Abs(Prev) + .02f) bMono = false; Prev = Yaw;
}
void USAViewTest::Report(const TCHAR* N, float Delay)
{
	UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 %s 起始 %.1f° 开始回正 %.3f s 到位 %.3f s 过冲 %.4f° 单调 %d 末值 %.4f°"), N, YOff, Tb, Te, Ov, bMono, Yaw);
	Ck(FString(N) + TEXT("：按时开始回正"), Tb >= 0 && FMath::Abs(Tb - Delay) < .07f); Ck(FString(N) + TEXT("：回正用时 0.4~0.6 s"), Te - Tb > .38f && Te - Tb < .6f); Ck(FString(N) + TEXT("：无过冲且单调"), Ov < .02f && bMono && FMath::Abs(Yaw) < .05f);
}

void USAViewTest::Build()
{
	FSASettings& S = FSASettings::Get(); FSlateApplication& Ap = FSlateApplication::Get(); UGameViewportClient* V = GetWorld()->GetGameViewport(); auto& Cm = Car->Chassis->Cmd; auto& Dv = Car->Chassis->Drv;
	auto Do = [this](const TCHAR* N, float D, TFunction<void()> In, TFunction<void(float)> Each, TFunction<void()> Out) { Q.Add({ N, D, MoveTemp(In), MoveTemp(Each), MoveTemp(Out) }); };
	auto Back = [this, Do](const TCHAR* N, TFunction<void()> In, float Delay) { Do(N, Delay + 1.f, [this, In] { In(); Watch0(); }, [this](float X) { Watch(X); }, [this, N, Delay] { Report(N, Delay); }); };
	auto Home = [this, Do](float D = .1f) { Do(TEXT("复位"), D, [this] { Car->ResetTo(X0); }, nullptr, nullptr); };
	auto Hold = [this, Do](const TCHAR* N, const FKey& K, float D, TFunction<void()> Out) { Do(N, D, [this, K] { Key(K, true); }, nullptr, Out); };

	// 设置：旧存档没有这几项时取默认，新值能存能读
	Do(TEXT("存档"), .1f, nullptr, nullptr, [this] {
		FString P; if (!FParse::Value(FCommandLine::Get(), TEXT("SASet="), P)) P = FPaths::ProjectSavedDir() / TEXT("viewtest.ini"); FFileHelper::SaveStringToFile(TEXT("SA_SETTINGS 1\nCamDist=1.250\nTCS=0\nABS=0\nAssist=0\nKeyThrottle=I\n"), *P); FSASettings O; O.Load();
		Ck(TEXT("旧存档可读，新增三项取默认"), O.CamDist == 1.25f && O.bTcs && O.bAbs && O.Assist == 2 && O.K(ESAKey::Throttle) == EKeys::I && O.ViewSens == 1 && !O.bViewInvY && O.bMouseView); O.ViewSens = 1.7f; O.bViewInvY = true; O.bMouseView = false; O.bAbs = false; O.Save(); FSASettings R; R.Load(); Ck(TEXT("新增三项能存能读"), FMath::IsNearlyEqual(R.ViewSens, 1.7f, .001f) && R.bViewInvY && !R.bMouseView && R.bTcs && !R.bAbs && R.CamDist == 1.25f); IFileManager::Get().Delete(*P); });
	Do(TEXT("静止"), .6f, nullptr, nullptr, [this, V, &Ap] { Ck(TEXT("没有输入时视角在正后方"), FMath::Abs(Yaw) < .05f); UE_LOG(LogTemp, Display, TEXT("SA_VIEW 捕获 高精度 %d 视口捕获 %d 光标 %d"), Ap.GetPlatformApplication()->IsUsingHighPrecisionMouseMode(), V->GetGameViewportWidget()->HasMouseCapture(), PC->ShouldShowMouseCursor()); Ck(TEXT("进游戏后鼠标已捕获、光标隐藏"), V->GetGameViewportWidget()->HasMouseCapture() && !PC->ShouldShowMouseCursor()); });

	// 方向键：转视角、不驾驶、松开立即回正
	Do(TEXT("按住 →"), .9f, [this] { Key(EKeys::Right, true); Hud = 0; MaxY = 0; }, [this, &Cm, &Dv](float) { Hud += Cm.KeySteer != 0 || Cm.KeyThrottle != 0 || Cm.KeyBrake != 0 || Dv.steer != 0; }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 按住 → 0.9 s 转过 %.1f°"), Yaw); Ck(TEXT("按住 → 视角向右转"), Yaw > 90 && Yaw < 150); Ck(TEXT("→ 不转方向盘"), Hud == 0); });
	Back(TEXT("松开 →"), [this] { Key(EKeys::Right, false); }, 0);
	Do(TEXT("按住 ← 越过 180°"), 1.75f, [this] { Key(EKeys::Left, true); }, nullptr, [this] { Ck(TEXT("按住 ← 可整圈转，过 180° 后从另一侧算"), Yaw > 60 && Yaw < 150); });
	Back(TEXT("松开 ←（走最短方向）"), [this] { Key(EKeys::Left, false); }, 0);
	Do(TEXT("按住 ↑"), 2.f, [this, &Cm] { Key(EKeys::Up, true); A = Pit; Hud = 0; }, [this, &Cm, &Dv](float) { Hud += Cm.KeyThrottle != 0 || Dv.throttle != 0; }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 ↑ 俯仰变化 %.1f° 车速 %.3f km/h"), Pit - A, Car->Kmh()); Ck(TEXT("↑ 抬头且有限位"), Pit - A > 25 && Pit - A < 36); Ck(TEXT("↑ 不踩油门，车不动"), Hud == 0 && FMath::Abs(Car->Kmh()) < .1f); });
	Do(TEXT("按住 ↓"), 2.f, [this] { Key(EKeys::Up, false); Key(EKeys::Down, true); Hud = 0; }, [this, &Cm, &Dv](float) { Hud += Cm.KeyBrake != 0 || Dv.brake != 0; }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 ↓ 俯仰变化 %.1f°"), Pit - A); Ck(TEXT("↓ 低头且有限位"), Pit - A < -35 && Pit - A > -51); Ck(TEXT("↓ 不踩刹车"), Hud == 0); });
	Do(TEXT("松开 ↓"), .7f, [this] { Key(EKeys::Down, false); }, nullptr, [this] { Ck(TEXT("俯仰也回正"), FMath::Abs(Pit - A) < .1f); });

	// 打断
	Hold(TEXT("→"), EKeys::Right, .7f, nullptr); Do(TEXT("回正 0.2 s"), .2f, [this] { Key(EKeys::Right, false); }, nullptr, [this] { B = Yaw; });
	Do(TEXT("用鼠标打断"), 1.9f, [this] { Mouse(20, 0); }, [this](float X) { if (X > .1f) { if (Prev != 0) MaxY = FMath::Max(MaxY, FMath::Abs(Yaw - Prev)); Prev = Yaw; } else { Prev = 0; MaxY = 0; } }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 打断前 %.1f° 打断后 %.1f° 停住期间每帧最大变化 %.4f°"), B, Yaw, MaxY); Ck(TEXT("回正途中动鼠标立即打断，停在当前角度"), FMath::Abs(Yaw - B) < 14 && FMath::Abs(Yaw) > 20 && MaxY < .02f); });
	Do(TEXT("等回正"), 1.f, nullptr, nullptr, [this] { Ck(TEXT("打断后 2 s 重新回正"), FMath::Abs(Yaw) < .05f); });
	Hold(TEXT("→"), EKeys::Right, .7f, nullptr); Do(TEXT("回正 0.2 s"), .2f, [this] { Key(EKeys::Right, false); }, nullptr, [this] { B = Yaw; }); Do(TEXT("用 → 打断"), .3f, [this] { Key(EKeys::Right, true); }, nullptr, [this] { Ck(TEXT("回正途中再按方向键立即打断并继续转"), Yaw > B + 15); }); Back(TEXT("再次松开 →"), [this] { Key(EKeys::Right, false); }, 0);

	// 鼠标 / 触控板单指
	Do(TEXT("鼠标移动"), .5f, [this] { A = Pit; }, [this](float) { Mouse(10, -5); }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 鼠标转过 %.1f° 俯仰 %.1f°"), Yaw, Pit - A); Ck(TEXT("鼠标右移向右看、前推向上看"), Yaw > 20 && Pit - A > 5); });
	Back(TEXT("鼠标停止"), [] {}, 2);
	Do(TEXT("鼠标"), .2f, nullptr, [this](float) { Mouse(20, 0); }, nullptr); Do(TEXT("停 1.5 s"), 1.5f, nullptr, nullptr, nullptr); Back(TEXT("1.5 s 时又动一下鼠标，重新计时"), [this] { Mouse(20, 0); }, 2);
	Do(TEXT("鼠标"), .2f, nullptr, [this](float) { Mouse(20, 0); }, nullptr); Hold(TEXT("接着点 →"), EKeys::Right, .15f, nullptr); Back(TEXT("鼠标之后按放方向键，按方向键规则立即回正"), [this] { Key(EKeys::Right, false); }, 0);

	// 触控板双指、滚轮
	Do(TEXT("双指右滑"), .4f, nullptr, [this](float) { Swipe(8, 0); }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 双指右滑转过 %.1f°"), Yaw); Ck(TEXT("双指右滑向右看"), Yaw > 15); }); Back(TEXT("双指停止"), [] {}, 2);
	Do(TEXT("双指上滑"), .3f, [this] { A = Pit; }, [this](float) { Swipe(0, -6); }, [this] { Ck(TEXT("双指上滑向上看"), Pit - A > 8 && FMath::Abs(Yaw) < .05f); }); Do(TEXT("等回正"), 2.8f, nullptr, nullptr, nullptr);
	Do(TEXT("关闭自然滚动时右滑"), .3f, nullptr, [this](float) { Swipe(-8, 0, false); }, [this] { Ck(TEXT("系统关掉自然滚动，方向仍跟手指"), Yaw > 10); }); Do(TEXT("等回正"), 2.8f, nullptr, nullptr, nullptr);
	Do(TEXT("滚轮"), .2f, [this, &Ap] { A = Pit; Ap.OnMouseWheel(2.f); }, nullptr, [this] { Ck(TEXT("普通滚轮抬低视角"), Pit - A > 5); }); Do(TEXT("等回正"), 2.8f, nullptr, nullptr, [this] { Ck(TEXT("滚轮也在 2 s 后回正"), FMath::Abs(Pit - A) < .1f); });

	// 右摇杆
	Do(TEXT("右摇杆推右"), .6f, [this] { Hud = 0; }, [this, &Cm, &Dv](float) { Stick(1, 0); Hud += Cm.PadSteer != 0 || Dv.steer != 0; }, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 右摇杆 0.6 s 转过 %.1f°"), Yaw); Ck(TEXT("右摇杆转视角"), Yaw > 50); Ck(TEXT("右摇杆不转方向盘"), Hud == 0); });
	Back(TEXT("右摇杆松开"), [this] { Stick(0, 0); }, 0); Do(TEXT("摇杆死区"), .3f, nullptr, [this](float) { Stick(.12f, 0); }, [this] { Ck(TEXT("死区内的漂移不转视角"), FMath::Abs(Yaw) < .05f); Stick(0, 0); });

	// 菜单
	Hold(TEXT("→"), EKeys::Right, .5f, nullptr); Do(TEXT("按着 → 打开菜单"), .3f, [this] { Tap(EKeys::Escape); }, nullptr, [this, V, &S, &Ap] { B = Yaw; Ck(TEXT("菜单打开，鼠标已释放"), S.bMenuOpen && GetWorld()->IsPaused() && PC->ShouldShowMouseCursor() && !V->GetGameViewportWidget()->HasMouseCapture() && !Ap.GetPlatformApplication()->IsUsingHighPrecisionMouseMode()); Key(EKeys::Right, false); });
	Do(TEXT("菜单里乱动"), 1.f, [this] { Key(EKeys::Down, true); }, [this](float) { Mouse(9, 4); Swipe(7, 3); Stick(1, 1); }, [this] { Key(EKeys::Down, false); Stick(0, 0); UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 菜单前 %.3f° 菜单中 %.3f°"), B, Yaw); Ck(TEXT("菜单里视角不动"), FMath::Abs(Yaw - B) < .01f && FMath::Abs(Yaw) > 20); });
	Back(TEXT("关菜单后没有残留输入"), [this] { Tap(EKeys::Escape); }, 0);
	Do(TEXT("关菜单后"), .3f, nullptr, [this](float) { Mouse(10, 0); }, [this, V, &S] { Ck(TEXT("关菜单后鼠标重新捕获，移动即转视角"), !S.bMenuOpen && V->GetGameViewportWidget()->HasMouseCapture() && !PC->ShouldShowMouseCursor() && Yaw > 10); }); Do(TEXT("等回正"), 2.7f, nullptr, nullptr, nullptr);

	// 车库：方向键照旧是导航（需要 GameMode 运行）
	Do(TEXT("进车库"), .2f, [this] { G->SetActorTickEnabled(true); Mdl = Car->GetModel(); Kit0 = Car->Vis->Kit; Tap(EKeys::G); }, nullptr, [this] { Ck(TEXT("G 进车库"), Car->bGarage); }); Do(TEXT("车库里按 →"), .4f, [this] { Key(EKeys::Right, true); }, nullptr, [this] { Key(EKeys::Right, false); Ck(TEXT("车库里 → 换车或换件，不转视角"), (Car->GetModel() != Mdl || Car->Vis->Kit != Kit0) && Car->Look.Yaw == 0); Key(EKeys::Left, true); });
	Do(TEXT("出车库"), .3f, [this] { Key(EKeys::Left, false); Tap(EKeys::G); }, nullptr, [this] { Ck(TEXT("← 换回原样并离开车库"), !Car->bGarage && Car->GetModel() == Mdl && Car->Vis->Kit == Kit0); G->SetActorTickEnabled(false); }); Home(.4f);

	// 回看键优先
	Hold(TEXT("→"), EKeys::Right, .6f, nullptr); Do(TEXT("按住后视键"), .4f, [this, &S] { Key(S.K(ESAKey::LookBack), true); }, nullptr, [this] { Ck(TEXT("有偏移时按后视键看正后方，忽略方向键"), FMath::Abs(FMath::Abs(Yaw) - 180) < .1f); Key(EKeys::Right, false); });
	Do(TEXT("松开后视键"), .2f, [this, &S] { Key(S.K(ESAKey::LookBack), false); }, nullptr, [this] { Ck(TEXT("松开后视键回到正前方"), FMath::Abs(Yaw) < .05f); });

	// 车头视角限位
	Do(TEXT("车头视角"), .4f, [this, &S] { Tap(S.K(ESAKey::Camera)); }, nullptr, [this, &S] { Tap(S.K(ESAKey::Camera)); }); Do(TEXT("车头按住 →"), 2.f, [this] { Key(EKeys::Right, true); A = Pit; }, nullptr, [this] { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 车头视角最大转头 %.1f°"), Yaw); Ck(TEXT("车头视角转头有限位"), Car->CamMode == 2 && FMath::Abs(Yaw - ASACar::HoodYaw) < .2f); });
	Back(TEXT("车头视角松开 →"), [this] { Key(EKeys::Right, false); }, 0); Do(TEXT("换回"), .3f, [this, &S] { Tap(S.K(ESAKey::Camera)); }, nullptr, nullptr);

	// 设置项
	Do(TEXT("反转"), .4f, [this, &S] { S.bViewInvY = true; ++S.Rev; A = Pit; Key(EKeys::Up, true); }, nullptr, [this, &S] { Ck(TEXT("垂直反转生效"), Pit - A < -10); Key(EKeys::Up, false); S.bViewInvY = false; ++S.Rev; }); Do(TEXT("等"), .7f, nullptr, nullptr, nullptr);
	Do(TEXT("关鼠标视角"), .4f, [&S] { S.bMouseView = false; ++S.Rev; }, [this](float) { Mouse(10, 5); Swipe(8, 4); }, [this, &S] { Ck(TEXT("关闭鼠标视角后鼠标与双指都不转视角"), FMath::Abs(Yaw) < .05f); S.bMouseView = true; ++S.Rev; });
	Do(TEXT("灵敏度 ×2"), .3f, [&S] { S.ViewSens = 2; ++S.Rev; }, [this](float) { Mouse(4, 0); ++Fr; }, [this, &S] { S.ViewSens = 1; ++S.Rev; Ck(TEXT("灵敏度 200% 转角加倍"), FMath::Abs(Yaw - Fr * 4 * FSALook::MouseDeg * 2) < 1.7f); }); Do(TEXT("等"), 2.8f, nullptr, nullptr, nullptr);

	// 片头锁
	Do(TEXT("视角锁"), .5f, [this, &S] { Car->bViewLock = true; Key(S.K(ESAKey::Throttle), true); Key(EKeys::Right, true); Mdl = Car->CamMode; Tap(S.K(ESAKey::Camera)); Hud = 0; }, [this, &Cm, &Dv](float X) { if (X < .4f) { Mouse(10, 0); Swipe(8, 0); } Hud += X > .05f && (Cm.KeyThrottle != 0 || Dv.throttle > 0); }, [this, &S] { Ck(TEXT("bViewLock：视角、油门、切换键都无效"), FMath::Abs(Yaw) < .05f && Hud == 0 && Car->CamMode == Mdl && Car->bParked); Key(S.K(ESAKey::Throttle), false); Key(EKeys::Right, false); });
	Do(TEXT("解锁"), .3f, [this] { Car->bViewLock = false; }, nullptr, [this] { Ck(TEXT("解锁后没有残留的视角偏移"), FMath::Abs(Yaw) < .05f); });

	// WASD 驾驶；同一串驾驶按键跑三遍：前两遍不转视角（第二遍作对照），第三遍同时乱转视角；送进底盘的指令必须逐帧一致
	for (int32 Pass = 0; Pass < 3; ++Pass)
	{
		Home(.5f); Home(.5f);   // 复位两次：行驶中复位时首个物理步还带着旧速度，起点会偏约 0.9 cm，第二次从静止复位才和第一遍一样
		Do(Pass == 2 ? TEXT("驾驶并转视角") : TEXT("驾驶"), 4.f, [this, &S, Pass] { Key(S.K(ESAKey::Throttle), true); if (!Pass) Hist.Reset(); Fr = Off = Dif = 0; LastK = -1; }, [this, &S, &Cm, Pass](float X) {
			static int32 Ph = 0; if (X < .1f) Ph = 0; auto Go = [&](int32 I, float At0, ESAKey K, bool b) { if (Ph == I && X >= At0) { ++Ph; Key(S.K(K), b); } }; Go(0, 1.f, ESAKey::Right, true); Go(1, 1.3f, ESAKey::Right, false); Go(2, 1.8f, ESAKey::Left, true); Go(3, 2.3f, ESAKey::Left, false); Go(4, 3.f, ESAKey::Throttle, false); Go(5, 3.1f, ESAKey::Brake, true);
			if (X > 1.1f && X < 1.25f) Hud = Cm.KeySteer == 1 && Cm.KeyThrottle == 1; if (X > 1.9f && X < 2.2f && Hud == 1) Hud = Cm.KeySteer == -1 ? 1 : 0; if (X > 3.3f && Hud == 1) Hud = Cm.KeyBrake == 1 && Cm.KeyThrottle == 0;
			const float C[3] = { Cm.KeySteer + Cm.PadSteer, Cm.KeyThrottle + Cm.PadThrottle + (Cm.bHand ? 10.f : 0.f), Cm.KeyBrake + Cm.PadBrake }; for (int32 I = 0; I < 3; ++I) if (!Pass) Hist.Add(C[I]); else if (!Hist.IsValidIndex(Fr * 3 + I) || Hist[Fr * 3 + I] != C[I]) ++Dif;
			if (Pass == 2) { const int32 K = int32(X * 4) % 4; if (K != LastK) { for (int32 I = 0; I < 3; ++I) if (I == K || I == LastK) { static const FKey Vk[] = { EKeys::Left, EKeys::Down, EKeys::Right }; Key(Vk[I], I == K); } LastK = K; } Mouse(7, K == 3 ? 5 : -3); Swipe(K == 3 ? 9 : 0, 4); Stick(K == 1 ? .6f : 0, 0); Off += FMath::Abs(Yaw) > 5; }
			++Fr; }, [this, &S, Pass] {
			const FVector P = Car->GetActorLocation(); Key(S.K(ESAKey::Brake), false); if (!Pass) { End = P; UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 WASD 行驶 %.1f m"), FVector::Dist(P, X0.GetLocation()) / 100); Ck(TEXT("WASD 正常驾驶（油门、左右、刹车）"), Hud == 1 && FVector::Dist(P, X0.GetLocation()) > 800); return; }
			for (const FKey& K : { EKeys::Left, EKeys::Down, EKeys::Right }) Key(K, false); Stick(0, 0); UE_LOG(LogTemp, Display, TEXT("SA_VIEW 量测 %s 驾驶指令不一致 %d 处 / %d 帧，终点与第一遍差 %.2f cm，转视角帧 %d"), Pass == 1 ? TEXT("对照组（不转视角）") : TEXT("转视角组"), Dif, Fr, FVector::Dist(P, End), Off);
			if (Pass == 2) Ck(TEXT("转视角不影响驾驶输入"), Hud == 1 && Dif == 0 && Off > Fr / 3); });
	}
	Do(TEXT("收尾"), .3f, nullptr, nullptr, nullptr);
}

/** 随机转视角：键、鼠标、双指、摇杆，约每 0.35 s 换一次 */
void USAViewTest::Stir(float Dt)
{
	if (!Car->bCamCheck) { Car->bCamCheck = true; PC->SetInputMode(FInputModeGameOnly()); PC->SetShowMouseCursor(false); } static int32 K = 0; static float Mode = 0; static const FKey Ks[] = { EKeys::Left, EKeys::Right, EKeys::Up, EKeys::Down }; ++Fr; const float D = FMath::Abs(Car->Look.Yaw); MaxY = FMath::Max(MaxY, D); Off += D > 5 || FMath::Abs(Car->Look.Pitch) > 3;
	if ((StirT -= Dt) <= 0) { StirT = Rn.FRandRange(.15f, .6f); for (const FKey& X : Ks) Key(X, false); Stick(0, 0); K = Rn.RandRange(0, 9); if (K < 4) Key(Ks[K], true); else if (K < 6) { Key(Ks[K - 4], true); Key(Ks[Rn.RandRange(2, 3)], true); } }
	if (K == 6) Mouse(Rn.RandRange(-40, 40), Rn.RandRange(-25, 25)); if (K == 7) Swipe(Rn.FRandRange(-5, 25), Rn.FRandRange(-8, 8)); if (K == 8) Stick(Rn.FRandRange(-1, 1), Rn.FRandRange(-1, 1));
	if (!Has(TEXT("SACamTest")) && (Mode += Dt) > 5) { Mode = 0; Car->NextCamera(); }   // 9：什么都不动，让它回正
}
/** 每个机位等 24 帧让画面稳定再截 */
void USAViewTest::Shots()
{
	struct FS { int32 Mode; float Y, P; const TCHAR* N; }; static const FS Ch[] = { { 0, 0, 0, TEXT("追尾") }, { 0, 90, 0, TEXT("追尾右90") }, { 0, 180, 0, TEXT("追尾180") }, { 0, -45, -50, TEXT("追尾俯视") }, { 0, 30, 35, TEXT("追尾仰视") }, { 1, -90, 0, TEXT("近尾左90") } }, Hd[] = { { 2, 0, 0, TEXT("前") }, { 2, ASACar::HoodYaw, 0, TEXT("右") }, { 2, -ASACar::HoodYaw, -18, TEXT("左下") } };
	static const FS St[] = { { 3, 0, 0, TEXT("座舱前") }, { 3, -60, -12, TEXT("座舱左") }, { 3, 60, -12, TEXT("座舱右") } }; static const bool bSeat = Has(TEXT("SASeatShot")); const FS* Hq = bSeat ? St : Hd;
	const int32 Nc = bSeat ? 0 : UE_ARRAY_COUNT(Ch), Nh = UE_ARRAY_COUNT(Hd), I = At < 0 ? 0 : At; if (I >= Nc + FSACarSpec::All().Num() * Nh) { if (++Fr > 40) FPlatformMisc::RequestExit(false); return; } const FS& X = I < Nc ? Ch[I] : Hq[(I - Nc) % Nh]; if (At < 0) { if (++Fr < 200) return; At = 0; Fr = 0; }
	if (Fr == 0) { if (I >= Nc && (I - Nc) % Nh == 0) Car->SetModel((I - Nc) / Nh); Car->CamMode = X.Mode; } Car->Look.Yaw = X.Y; Car->Look.Pitch = X.P; const bool bNew = I >= Nc && (I - Nc) % Nh == 0;
	if (++Fr == (bNew ? 50 : 24)) FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/look_%02d_%s_%s.png"), I, I < Nc ? TEXT("chase") : *Car->Chassis->CarId, X.N), I == 0, false); if (Fr > (bNew ? 53 : 27)) { Fr = 0; ++At; }
}
void USAViewTest::Deinitialize() { if (Car && Has(TEXT("SACamLook"))) UE_LOG(LogTemp, Display, TEXT("SA_VIEW cam 帧 %d 转视角帧 %d 最大偏角 %.0f° 复核帧 %d 违规 %d %s"), Fr, Off, MaxY, Car->CamFrames, Car->CamBad, *Car->CamWhy); Super::Deinitialize(); }

void USAViewTest::Tick(float Dt)
{
	Super::Tick(Dt); if (!Car) { G = GetWorld()->GetAuthGameMode<ASAGameMode>(); PC = GetWorld()->GetFirstPlayerController(); if (!G || !PC || !G->Car || !G->bPlaced || G->WarmAt >= 0 || GetWorld()->GetTimeSeconds() < 3) return; Car = G->Car; bRaw = GetWorld()->GetGameViewport()->GetGameViewport()->GetSizeXY() == FIntPoint::ZeroValue; UE_LOG(LogTemp, Display, TEXT("SA_VIEW 事件通道：%s"), bRaw ? TEXT("无渲染，视口尺寸为 0，键鼠改由 PlayerController::InputKey 注入") : TEXT("FSlateApplication 全程")); FSlateApplication::Get().SetAllUserFocusToGameViewport(); T = 0; }
	if (!Has(TEXT("SAViewTest"))) { if (Has(TEXT("SAViewShot"))) Shots(); else { Stir(Dt); SendStick(); } return; } if (At < -1) return; const float Rl = FApp::GetDeltaTime(); T += Rl;
	if (At == -1)   // 高空平台：没有遮挡，机位只随视角变
	{
		if (!Q.Num()) { G->SetActorTickEnabled(false); const FVector C0(0, 0, 60000); auto* F = GetWorld()->SpawnActor<AStaticMeshActor>(C0 - FVector(0, 0, 500), FRotator::ZeroRotator); F->SetMobility(EComponentMobility::Movable); F->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); F->SetActorScale3D(FVector(4000, 4000, 10)); F->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll")); Build(); T = 0; return; }
		if (T < .5f) return; Car->Settle(FVector(0, 0, 60000), 30, X0); Car->ResetTo(X0); Base = X0.Rotator().Yaw; At = 0; T = -.3f; return;
	}
	SendStick(); const FRotator R = PC->PlayerCameraManager->GetCameraRotation(); Yaw = FRotator::NormalizeAxis(R.Yaw - Base); Pit = FRotator::NormalizeAxis(R.Pitch); if (T < 0) return;
	if (T == Rl || !Q[At].Name.StartsWith(TEXT("*"))) { if (!Q[At].Name.StartsWith(TEXT("*"))) { Q[At].Name = TEXT("*") + Q[At].Name; T = 0; if (Q[At].In) Q[At].In(); return; } }
	if (Q[At].Each) Q[At].Each(T); if (T + 1e-4f < Q[At].Dur) return; if (Q[At].Out) Q[At].Out(); T = 0; if (++At >= Q.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_VIEW 结束 共 %d 项 失败 %d 项"), Num, Bad); At = -2; FPlatformMisc::RequestExit(false); }
}
