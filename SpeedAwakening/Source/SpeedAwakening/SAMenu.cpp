#include "SAMenu.h"
#include "SAAttract.h"
#include "SAMap.h"
#include "SACar.h"
#include "SAGarage.h"
#include "SAGameMode.h"
#include "SARace.h"
#include "SASettings.h"
#include "SAShell.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Engine/Console.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/GameViewportClient.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/GameUserSettings.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "UnrealClient.h"
#include "HAL/PlatformApplicationMisc.h"
#include "Input/HittestGrid.h"
#include "Widgets/SLeafWidget.h"

namespace
{
	const FLinearColor Cy(.2f, .9f, 1), Wh(1, 1, 1), Mg(1, .25f, .6f), Am(1, .72f, .1f), Ink(.004f, .006f, .012f), Gr(.75f, .78f, .8f), Dim(1, 1, 1, .32f);   // 与 HUD 同一套颜色
	const TCHAR* KeyName[int32(ESAKey::Num)] = { TEXT("左转"), TEXT("右转"), TEXT("油门"), TEXT("刹车 / 倒车"), TEXT("手刹"), TEXT("升挡"), TEXT("降挡"), TEXT("切换视角"), TEXT("后视"), TEXT("重置并修复"), TEXT("昼夜"), TEXT("电子稳定模式"), TEXT("牵引力控制"), TEXT("防抱死"), TEXT("自动 / 手动挡"), TEXT("换乘停着的车"), TEXT("地图"), TEXT("开始赛事") };
	const TCHAR* PadName[int32(ESAKey::Num)] = { TEXT("左摇杆"), TEXT("左摇杆"), TEXT("右扳机"), TEXT("左扳机"), TEXT("A"), TEXT("B"), TEXT("X"), TEXT("Y"), TEXT("按下右摇杆"), TEXT("十字键 ↓"), TEXT("按下左摇杆"), TEXT("十字键 ↑"), TEXT("十字键 ←"), TEXT("十字键 →"), TEXT("RB"), TEXT("LB"), TEXT("View"), TEXT("光圈内 RB") };
	const TCHAR* TabName[] = { TEXT("画面"), TEXT("声音"), TEXT("操作"), TEXT("驾驶"), TEXT("显示") };
	FString KeyText(const FKey& K)
	{
		static const TMap<FKey, FString> M = { { EKeys::SpaceBar, TEXT("空格") }, { EKeys::BackSpace, TEXT("退格") }, { EKeys::Enter, TEXT("回车") }, { EKeys::LeftShift, TEXT("左 Shift") }, { EKeys::RightShift, TEXT("右 Shift") }, { EKeys::LeftControl, TEXT("左 Ctrl") }, { EKeys::RightControl, TEXT("右 Ctrl") }, { EKeys::LeftAlt, TEXT("左 Alt") }, { EKeys::RightAlt, TEXT("右 Alt") }, { EKeys::CapsLock, TEXT("大写锁定") }, { EKeys::Delete, TEXT("删除") }, { EKeys::Left, TEXT("←") }, { EKeys::Right, TEXT("→") }, { EKeys::Up, TEXT("↑") }, { EKeys::Down, TEXT("↓") } };
		const FString* S = M.Find(K); return S ? *S : K.GetDisplayName(false).ToString();
	}
	void Force(const TCHAR* N, float V) { if (IConsoleVariable* C = IConsoleManager::Get().FindConsoleVariable(N); C && C->GetFloat() != V) C->Set(V, ECVF_SetByCode); }
	float CVar(const TCHAR* N) { const IConsoleVariable* C = IConsoleManager::Get().FindConsoleVariable(N); return C ? C->GetFloat() : 0; }

	/** 抢在游戏之前看到按键；鼠标与摇杆模拟量不拦 */
	class FSAMenuIn : public IInputProcessor
	{
	public:
		TWeakObjectPtr<USAMenu> M;
		virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}
		virtual bool HandleKeyDownEvent(FSlateApplication&, const FKeyEvent& E) override
		{
			const FKey K = E.GetKey(); if (!M.IsValid()) return false;
			if ((E.IsControlDown() || E.IsCommandDown() || E.IsAltDown()) && K != EKeys::Escape && !K.IsModifierKey() && !K.IsGamepadKey()) return false;   // Cmd+Q、Alt+回车 交给系统与引擎
			return M->OnKey(K, E.IsRepeat());
		}
		virtual bool HandleKeyUpEvent(FSlateApplication&, const FKeyEvent& E) override { return M.IsValid() && M->OnKeyUp(E.GetKey()); }
		virtual const TCHAR* GetDebugName() const override { return TEXT("SAMenu"); }
	};

	struct FRow
	{
		enum EKind { Head, Choice, Slide, Bind, Act } Kind = Head; FString Label, Note; TFunction<FString()> Val; TFunction<void(int32)> Step; TFunction<float()> Frac; TFunction<void(float)> Set; TFunction<void()> Go; TFunction<bool()> Off; int32 Key = -1;
		bool IsOff() const { return Off && Off(); }
	};
	struct FHit { enum EKind { Row, Prev, Next, Bar, Tab, Back, Dlg } Kind; int32 I; float X, Y, W, H; };
}

/** 整个菜单是一个自绘控件。版面以 1080 高为基准按视口高度缩放，宽度变化只改左右留白与说明栏位置，因此 4:3 到超宽屏都放得下。 */
class SSAMenu : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SSAMenu) {} SLATE_END_ARGS()
	enum EPage { Main, Set, Help, About }; enum EDlg { None, Quit, Video };
	USAMenu* M = nullptr; EPage Page = Main; EDlg Dlg = None; int32 Tab = 0, Sel = 0, MainSel = 0, First = 0, DlgSel = 0, Cap = -1, Drag = -1; FKey Dup; FString CapMsg; bool bPad = false; TArray<FRow> Rows; FIntPoint WantRes; int32 WantMode = 2; TArray<FIntPoint> FullList, WinList; const TArray<FIntPoint>& Res() const { return WantMode == 2 ? WinList : FullList; }
	mutable TArray<FHit> Hits; mutable float Un = 1, Slide = 0; mutable bool bFollow = true; mutable double Last = 0; mutable int32 Shown = 0;

	void Construct(const FArguments&, USAMenu* In) { M = In; Build(); }
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }

	// ---------------------------------------------------------------- 内容

	/** 片头里还没进入驾驶，地图与赛事不可用 */ bool Shut(int32 I) const { const ASAGameMode* G = M->Game(); return (I == 5 || I == 6) && G && G->bAttract; }
	static int32 NMain() { return 10; }
	static const TCHAR* MainName(int32 I) { static const TCHAR* N[] = { TEXT("继续"), TEXT("重置车辆"), TEXT("车库"), TEXT("设置"), TEXT("操作说明"), TEXT("地图"), TEXT("赛事"), TEXT("返回片头"), TEXT("关于与版权"), TEXT("退出游戏") }; return N[I]; }
	static const TCHAR* MainNote(int32 I) { static const TCHAR* N[] = { TEXT("从暂停的地方接着开"), TEXT("修好车并放回最近的安全路面。比赛中放回赛道，计时继续走"), TEXT("给当前的车换件、改颜色，比赛中不能进。换车要开到地图上的停车点"), TEXT("画面、声音、操作、驾驶、显示"), TEXT("键盘与手柄的全部按键"), TEXT("看停车点和路线起点，设目的地并导航"), TEXT("选五条路线，看目标和个人最佳；比赛中可以重来或放弃"), TEXT("车放回安全路面，回到开场画面，进行中的比赛会放弃"), TEXT("版本、地图数据与软件组件的署名"), TEXT("回到桌面") }; return N[I]; }

	void Touch(bool bSave = true) { FSASettings& S = FSASettings::Get(); ++S.Rev; M->ApplyImage(); if (bSave) S.Save(); }
	void Go(EPage P, int32 T = 0) { Page = P; Tab = T; Cap = -1; First = 0; bFollow = true; Build(); Sel = 0; Move(0); }

	void Build()
	{
		Rows.Reset(); if (Page != Set) return; FSASettings& S = FSASettings::Get(); UGameUserSettings* U = GEngine->GetGameUserSettings();
		auto Add = [this](FRow::EKind K, const TCHAR* L, const TCHAR* N) -> FRow& { FRow& R = Rows.AddDefaulted_GetRef(); R.Kind = K; R.Label = L; R.Note = N; return R; };
		auto Pick = [this, &Add](const TCHAR* L, const TCHAR* N, TArray<FString> Opt, TFunction<int32()> Get, TFunction<void(int32)> Put) -> FRow&
		{
			FRow& R = Add(FRow::Choice, L, N); R.Val = [Opt, Get] { const int32 I = Get(); return Opt.IsValidIndex(I) ? Opt[I] : FString(TEXT("自定义")); };
			R.Step = [Opt, Get, Put](int32 D) { const int32 I = Get(), Q = Opt.Num(); const int32 J = !Opt.IsValidIndex(I) ? (D > 0 ? Q - 1 : 0) : D == 2 ? (I + 1) % Q : FMath::Clamp(I + D, 0, Q - 1); if (J != I) Put(J); }; return R;   // D=2：回车循环
		};
		auto Flag = [this, &Pick](const TCHAR* L, const TCHAR* N, bool& B) -> FRow& { bool* P = &B; return Pick(L, N, { TEXT("关闭"), TEXT("开启") }, [P] { return int32(*P); }, [this, P](int32 I) { *P = I > 0; Touch(); }); };
		auto Num = [this, &Add](const TCHAR* L, const TCHAR* N, float& V, float Lo, float Hi, float St, TFunction<FString(float)> Fm) -> FRow&
		{
			float* P = &V; FRow& R = Add(FRow::Slide, L, N); R.Val = [P, Fm] { return Fm(*P); }; R.Frac = [P, Lo, Hi] { return FMath::Clamp((*P - Lo) / (Hi - Lo), 0.f, 1.f); };
			auto Put = [this, P, Lo, Hi, St](float X, bool bSave) { X = FMath::Clamp(Lo + FMath::RoundToFloat((X - Lo) / St) * St, Lo, Hi); if (!FMath::IsNearlyEqual(X, *P, St * .1f)) { *P = X; Touch(bSave); } };
			R.Step = [P, St, Put](int32 D) { if (D != 2) Put(*P + D * St, true); }; R.Set = [Lo, Hi, Put](float F) { Put(Lo + F * (Hi - Lo), false); }; return R;
		};
		if (Tab == 0)
		{
			FIntPoint R; int32 Md; USAMenu::VideoNow(R, Md); WantRes = R; WantMode = Md; FullList.Reset(); UKismetSystemLibrary::GetSupportedFullscreenResolutions(FullList); WinList.Reset(); UKismetSystemLibrary::GetConvenientWindowedResolutions(WinList); const FIntPoint Dk = USAMenu::Desk();
			for (const FIntPoint& X : { FIntPoint(1280, 720), FIntPoint(1600, 900), FIntPoint(1920, 1080), FIntPoint(2560, 1440) }) WinList.Add(X);
			auto Tidy = [](TArray<FIntPoint>& A) { TArray<FIntPoint> O; for (const FIntPoint& X : A) if (X.X >= 1024 && X.Y >= 600) O.AddUnique(X); O.Sort([](const FIntPoint& B, const FIntPoint& C) { return B.X != C.X ? B.X < C.X : B.Y < C.Y; }); A = O; };
			if (Md == 0) FullList.Add(R); if (Dk.X > 0) { FullList.RemoveAll([Dk](const FIntPoint& X) { return X.X > Dk.X || X.Y > Dk.Y; }); FullList.Add(Dk); } Tidy(FullList); WinList.RemoveAll([](const FIntPoint& X) { return USAMenu::FitWindow(X) != X; }); if (Md == 2) WinList.Add(R); Tidy(WinList); if (!WinList.Num()) WinList.Add(FIntPoint(1024, 600)); if (!FullList.Num()) FullList.Add(R);
			Add(FRow::Head, TEXT("显示器"), TEXT("")); static const int32 Od[] = { 2, 1, 0 };
			auto Same = [this] { FIntPoint A; int32 B; USAMenu::VideoNow(A, B); return B == WantMode && (WantMode == 1 || A == WantRes); }; auto Use = [this] { M->TryVideo(WantRes, WantMode); Dlg = Video; DlgSel = 0; };
			FRow& Wm = Pick(TEXT("窗口模式"), TEXT("← → 选好后按回车应用。切换后再按一次回车保留；15 秒内没有确认就自动还原。"), { TEXT("窗口"), TEXT("无边框全屏"), TEXT("独占全屏") }, [this] { return WantMode == 2 ? 0 : WantMode == 1 ? 1 : 2; }, [this, Dk](int32 I) { WantMode = Od[I]; const TArray<FIntPoint>& A = Res(); if (WantMode == 1) WantRes = Dk; else if (!A.Contains(WantRes)) WantRes = WantMode == 0 && A.Contains(Dk) ? Dk : A.Last(); });
			{ auto St = Wm.Step; Wm.Go = [St, Same, Use] { if (Same()) St(2); else Use(); }; }
			FRow& Rs = Add(FRow::Choice, TEXT("分辨率"), TEXT("输出画面的大小，按回车应用。无边框全屏始终使用屏幕的原生分辨率。")); Rs.Val = [this] { return FString::Printf(TEXT("%d × %d"), WantRes.X, WantRes.Y); }; Rs.Off = [this] { return WantMode == 1; };
			Rs.Step = [this](int32 D) { const TArray<FIntPoint>& A = Res(); const int32 I = A.IndexOfByKey(WantRes), Q = A.Num(); WantRes = A[I < 0 ? Q - 1 : D == 2 ? (I + 1) % Q : FMath::Clamp(I + D, 0, Q - 1)]; }; { auto St = Rs.Step; Rs.Go = [St, Same, Use] { if (Same()) St(2); else Use(); }; }
			FRow& Ap = Add(FRow::Act, TEXT("应用窗口与分辨率"), TEXT("切换显示模式，随后 15 秒内按回车保留。")); Ap.Go = Use; Ap.Off = Same; Ap.Val = [] { return FString(); };
			auto Eng = [this, U] { U->ApplyNonResolutionSettings(); U->SaveSettings(); Touch(); };
			Pick(TEXT("垂直同步"), TEXT("开启后画面不撕裂，但帧率不会超过显示器刷新率，操作延迟略增。"), { TEXT("关闭"), TEXT("开启") }, [] { return int32(CVar(TEXT("r.VSync")) > 0); }, [U, Eng](int32 I) { U->SetVSyncEnabled(I > 0); Eng(); });
			static const float Lim[] = { 0, 30, 60, 90, 120, 144, 165, 240 }; TArray<FString> Ln; for (float X : Lim) Ln.Add(X > 0 ? FString::Printf(TEXT("%.0f 帧"), X) : TEXT("不限"));
			Pick(TEXT("帧率上限"), TEXT("限制每秒最多画多少帧。笔记本发热或风扇声大时可以调低。"), Ln, [U] { for (int32 I = 0; I < UE_ARRAY_COUNT(Lim); ++I) if (FMath::IsNearlyEqual(U->GetFrameRateLimit(), Lim[I], .5f)) return I; return -1; }, [U, Eng](int32 I) { U->SetFrameRateLimit(Lim[I]); Eng(); });
			Add(FRow::Head, TEXT("画质"), TEXT("")); const TArray<FString> Lv = { TEXT("最低"), TEXT("低"), TEXT("中"), TEXT("高"), TEXT("电影") };
			struct FQ { const TCHAR *L, *N; int32 (UGameUserSettings::*Get)() const; void (UGameUserSettings::*Put)(int32); };
			static const FQ Qs[] = { { TEXT("阴影"), TEXT("阴影的清晰度与远近范围。对帧率影响较大。"), &UGameUserSettings::GetShadowQuality, &UGameUserSettings::SetShadowQuality }, { TEXT("反射"), TEXT("车漆、玻璃和路面的倒影。“最低”和“低”改用较省的屏幕空间反射或关闭。"), &UGameUserSettings::GetReflectionQuality, &UGameUserSettings::SetReflectionQuality }, { TEXT("全局光照"), TEXT("霓虹和天光在楼体、路面之间的反弹光。对帧率影响最大，“最低”会关闭实时反弹光。"), &UGameUserSettings::GetGlobalIlluminationQuality, &UGameUserSettings::SetGlobalIlluminationQuality }, { TEXT("纹理"), TEXT("贴图清晰度，主要占用显存。"), &UGameUserSettings::GetTextureQuality, &UGameUserSettings::SetTextureQuality }, { TEXT("特效"), TEXT("半透明物体受光、体积云等效果的精细程度。"), &UGameUserSettings::GetVisualEffectQuality, &UGameUserSettings::SetVisualEffectQuality }, { TEXT("后处理"), TEXT("运动模糊、泛光与环境光遮蔽。“最低”会关闭运动模糊。"), &UGameUserSettings::GetPostProcessingQuality, &UGameUserSettings::SetPostProcessingQuality }, { TEXT("可视距离"), TEXT("远处物体的显示距离。"), &UGameUserSettings::GetViewDistanceQuality, &UGameUserSettings::SetViewDistanceQuality }, { TEXT("抗锯齿"), TEXT("边缘平滑与画面稳定程度。"), &UGameUserSettings::GetAntiAliasingQuality, &UGameUserSettings::SetAntiAliasingQuality }, { TEXT("植被"), TEXT("当前城市的树木是固定摆放的，不随档位增减，所以这一项暂时不起作用。"), &UGameUserSettings::GetFoliageQuality, &UGameUserSettings::SetFoliageQuality } };
			Pick(TEXT("总画质"), TEXT("低：最省显存，反弹光从简，倒影用屏幕内的画面代替。\n中：反弹光与倒影都是实时的，精度减半。\n高：全部效果。\n切换立即生效。"), { TEXT("低"), TEXT("中"), TEXT("高") }, [] { return sashell::Tier(); }, [Eng](int32 I) { sashell::SetTier(I); Eng(); });
			for (const FQ& X : Qs) { const FQ* P = &X; Pick(X.L, X.N, Lv, [U, P] { return (U->*P->Get)(); }, [U, P, Eng](int32 I) { (U->*P->Put)(I); Eng(); }).Off = [P] { return P->Get == &UGameUserSettings::GetFoliageQuality; }; }
			static const float Sc[] = { 0, 40, 50, 60, 70, 80, 90, 100 }; TArray<FString> Sn = { FString::Printf(TEXT("动态 %d%%～%d%%"), M->DynMin, M->DynMax) }; for (float X : Sc) if (X > 0) Sn.Add(FString::Printf(TEXT("固定 %.0f%%"), X));
			Pick(TEXT("渲染分辨率"), TEXT("画面先按这个比例渲染，再放大到输出分辨率。动态模式会在画面重的时候自动降低比例来保帧率。"), Sn, [&S] { for (int32 I = 0; I < UE_ARRAY_COUNT(Sc); ++I) if (FMath::IsNearlyEqual(S.RenderScale, Sc[I], .5f)) return I; return -1; }, [this, &S](int32 I) { S.RenderScale = Sc[I]; Touch(); });
			Num(TEXT("亮度"), TEXT("0 是标准亮度。调节时背景会变亮，方便直接对比。"), S.Gamma, 1.6f, 2.8f, .1f, [](float V) { const int32 I = FMath::RoundToInt((V - 2.2f) * 10); return I ? FString::Printf(TEXT("%+d"), I) : FString(TEXT("0")); });
		}
		else if (Tab == 1)
		{
			auto Pv = [](float V) { return FString::Printf(TEXT("%.0f%%"), V * 100); };
			Num(TEXT("主音量"), TEXT("全部声音的总音量。"), S.VolMaster, 0, 1, .05f, Pv); Num(TEXT("引擎"), TEXT("自己这辆车的发动机、排气、涡轮和回火声。回到游戏后可以听到变化。"), S.VolEngine, 0, 1, .05f, Pv); Num(TEXT("音效"), TEXT("轮胎、风、碰撞、换挡，以及路上的车、轻轨和江边环境声。"), S.VolSfx, 0, 1, .05f, Pv); Num(TEXT("音乐"), TEXT("片头音乐的音量。驾驶时没有音乐。"), S.VolMusic, 0, 1, .05f, Pv);
			FRow& R = Add(FRow::Act, TEXT("恢复默认音量"), TEXT("主音量、引擎、音效 100%，音乐 80%。")); R.Val = [] { return FString(); }; R.Go = [this, &S] { const FSASettings D; S.VolMaster = D.VolMaster; S.VolEngine = D.VolEngine; S.VolSfx = D.VolSfx; S.VolMusic = D.VolMusic; Touch(); };
		}
		else if (Tab == 2)
		{
			Add(FRow::Head, TEXT("键盘按键"), TEXT("")); for (int32 I = 0; I < int32(ESAKey::Num); ++I) { FRow& R = Add(FRow::Bind, KeyName[I], TEXT("按回车或点击，然后按下新的按键。方向键只管视角，G 键始终是车库，这两组不能改。手柄键位固定，见“操作说明”。")); R.Key = I; R.Val = [&S, I] { return KeyText(S.Key[I]); }; R.Go = [this, I] { Cap = I; Dup = FKey(); CapMsg = TEXT("请按下新的按键，Esc 取消"); }; }
			FRow& Rk = Add(FRow::Act, TEXT("恢复默认按键"), TEXT("把上面全部按键改回出厂设置。")); Rk.Val = [] { return FString(); }; Rk.Go = [this, &S] { const FSASettings D; for (int32 I = 0; I < int32(ESAKey::Num); ++I) S.Key[I] = D.Key[I]; Touch(); };
			Num(TEXT("手柄震动"), TEXT("路面颠簸、碰撞、车轮抱死和打滑时手柄会震。0% 为关闭。只是反馈，不影响驾驶。"), S.Rumble, 0, 1, .1f, [](float V) { return V < .05f ? FString(TEXT("关闭")) : FString::Printf(TEXT("%.0f%%"), V * 100); });
			auto Pc = [](float V) { return FString::Printf(TEXT("%.0f%%"), V * 100); }; Add(FRow::Head, TEXT("视角"), TEXT(""));
			Num(TEXT("视角灵敏度"), TEXT("方向键、鼠标、触控板和右摇杆转动镜头的快慢。方向键和摇杆松开就回正，鼠标和触控板停 2 秒后回正。"), S.ViewSens, .3f, 3, .1f, Pc); Flag(TEXT("垂直反转"), TEXT("开启后，向上推是往下看，向下推是往上看。对方向键、鼠标、触控板和右摇杆都有效。"), S.bViewInvY); Flag(TEXT("鼠标与触控板转视角"), TEXT("开启后，移动鼠标、单指移动或双指滑动触控板都能转动镜头。关闭后只用方向键和右摇杆。"), S.bMouseView);
			FRow& Rv = Add(FRow::Act, TEXT("恢复默认视角"), TEXT("灵敏度 100%，不反转，鼠标与触控板可以转视角。")); Rv.Val = [] { return FString(); }; Rv.Go = [this, &S] { const FSASettings D; S.ViewSens = D.ViewSens; S.bViewInvY = D.bViewInvY; S.bMouseView = D.bMouseView; Touch(); };
			Add(FRow::Head, TEXT("转向手感"), TEXT(""));
			Num(TEXT("键盘转向速度"), TEXT("按住转向键时方向打得多快。松开后的归零速度固定，不受这项影响。"), S.SteerSpeed, .5f, 2, .1f, Pc); Num(TEXT("手柄死区"), TEXT("摇杆偏离中心多少才开始转向。松手后车会跑偏就调大。"), S.PadDead, 0, .4f, .01f, Pc); Num(TEXT("手柄转向曲线"), TEXT("数值越大，摇杆中间越细腻；1.00 为线性。"), S.PadCurve, 1, 3, .05f, [](float V) { return FString::Printf(TEXT("%.2f"), V); });
			FRow& Rs = Add(FRow::Act, TEXT("恢复默认手感"), TEXT("把转向速度、死区和曲线改回出厂设置。")); Rs.Val = [] { return FString(); }; Rs.Go = [this, &S] { const FSASettings D; S.SteerSpeed = D.SteerSpeed; S.PadDead = D.PadDead; S.PadCurve = D.PadCurve; Touch(); };
		}
		else if (Tab == 3)
		{
			Add(FRow::Head, TEXT("默认开启 TCS 与 ABS，关闭 ESC"), TEXT(""));
			Flag(TEXT("牵引力控制  TCS"), TEXT("开启后，驱动轮打滑时自动收油。关闭时油门完全由你控制，大马力后驱车容易甩尾，想漂移请关闭。"), S.bTcs);
			Flag(TEXT("防抱死  ABS"), TEXT("开启后，车轮快抱死时自动松一点刹车，刹车时还能转向。关闭时踩死会抱死，车会直着往前滑。"), S.bAbs);
			Pick(TEXT("电子稳定  ESC"), TEXT("稳定：车身一有侧滑就介入。\n运动：允许漂移，快要打转时才介入。\n关闭：从不介入。"), { TEXT("稳定"), TEXT("运动"), TEXT("关闭") }, [&S] { return S.Assist; }, [this, &S](int32 I) { S.Assist = I; Touch(); });
			Pick(TEXT("轮胎"), TEXT("性能街胎：抓地比原厂高 12%，过弯更快，刹车更短。\n原厂胎：按实车资料的抓地，重心转移和打滑更早出现。"), { TEXT("原厂胎"), TEXT("性能街胎") }, [&S] { return int32(S.bTyre); }, [this, &S](int32 I) { S.bTyre = I > 0; Touch(); });
			Add(FRow::Head, TEXT("变速箱"), TEXT("")); Pick(TEXT("换挡方式"), TEXT("自动：车自己升降挡。\n手动：用升挡和降挡键换挡，忘了升挡会顶在断油转速。"), { TEXT("手动"), TEXT("自动") }, [&S] { return int32(S.bAuto); }, [this, &S](int32 I) { S.bAuto = I > 0; Touch(); });
			Add(FRow::Head, TEXT("赛事"), TEXT("")); Flag(TEXT("幽灵车"), TEXT("比赛时半透明重放这条路线上同档车的最佳成绩。没有碰撞，靠近时会变淡。"), S.bGhost); Flag(TEXT("赛事中的车流"), TEXT("关闭：比赛时赛道上没有其他车。\n开启：照常有车流，更像街头。下一局生效。"), S.bRaceCars);
			Pick(TEXT("对手水平"), TEXT("对手赛与锦标赛里对手的配速。对手和你开的是同一套物理的真车，没有加速作弊，也不会等你。\n下一局生效。"), { TEXT("新手"), TEXT("普通"), TEXT("高手") }, [&S] { return S.Foe; }, [this, &S](int32 I) { S.Foe = I; Touch(); });
			Add(FRow::Head, TEXT("街头"), TEXT("")); Pick(TEXT("天气"), TEXT("晴：干路面，原来的样子。\n小雨：路面全湿，抓地下降约两成，刹车更长。\n雨后：雨停了，路面还有水，抓地约少一成。\n多变：几分钟换一次。"), { TEXT("晴"), TEXT("小雨"), TEXT("雨后"), TEXT("多变") }, [&S] { return S.Weather; }, [this, &S](int32 I) { S.Weather = I; Touch(); });
			Flag(TEXT("街头玩法"), TEXT("自由驾驶时的测速点、漂移区、飞跃点、灯笼收集和漂移计分。关闭后路上不再出现标识。"), S.bStreet); Flag(TEXT("警车"), TEXT("在测速点跑得太快或连续撞车会引来警车。它会一直冲撞你，直到你拉开距离甩掉它。需要开启街头玩法。"), S.bPolice);
			FRow& R = Add(FRow::Act, TEXT("恢复默认驾驶设置"), TEXT("TCS 与 ABS 开启，ESC 关闭，性能街胎，自动挡，晴天，对手普通。")); R.Val = [] { return FString(); }; R.Go = [this, &S] { const FSASettings D; S.bTcs = D.bTcs; S.bAbs = D.bAbs; S.Assist = D.Assist; S.bAuto = D.bAuto; S.bTyre = D.bTyre; S.Weather = D.Weather; S.Foe = D.Foe; S.bStreet = D.bStreet; S.bPolice = D.bPolice; Touch(); };
		}
		else
		{
			Num(TEXT("视野"), TEXT("静止时的镜头视角。越大看得越宽、速度感越强，车速升高时还会再加宽。回到游戏后生效。"), S.Fov, 55, 100, 1, [](float V) { return FString::Printf(TEXT("%.0f°"), V); });
			Num(TEXT("镜头距离"), TEXT("车外视角下镜头离车的远近。回到游戏后生效。"), S.CamDist, .7f, 1.6f, .05f, [](float V) { return FString::Printf(TEXT("%.0f%%"), V * 100); });
			Flag(TEXT("仪表与提示"), TEXT("车速、转速、圈速和按键提示。关闭后画面上只剩重置等必要提示。"), S.bHud);
			Flag(TEXT("小地图"), TEXT("左下角的小地图和导航提示。关闭后仍可按地图键打开大地图。"), S.bMini);
			{ FRow& R = Add(FRow::Act, TEXT("重看驾驶引导"), TEXT("回到游戏后重新给出四条提示：方向盘、手刹与漂移、看四周与重置、地图与换车。只是提示，不会代你操作。")); R.Val = [] { return FString(FSASave::Get().Tips ? TEXT("") : TEXT("已开启")); }; R.Go = [] { FSASave::Get().Tips = 0; FSASave::Get().Save(); }; }
			Num(TEXT("界面大小"), TEXT("行车时仪表与提示的大小，菜单文字也会跟着变大。"), S.UiScale, .8f, 1.4f, .1f, [](float V) { return FString::Printf(TEXT("%.0f%%"), V * 100); });
			Flag(TEXT("高对比底板"), TEXT("给行车界面的文字垫一层深色底，菜单背景也更暗，亮背景下更容易看清。"), S.bContrast);
			Flag(TEXT("动态模糊"), TEXT("高速时画面边缘的拖影。看着头晕可以关掉。"), S.bBlur);
			Flag(TEXT("镜头随车速变化"), TEXT("车速升高时视野逐渐拉宽。关闭后视野固定不变，画面更稳，容易晕的话建议关闭。"), S.bSpeedCam);
			Flag(TEXT("切走窗口时暂停"), TEXT("切到别的程序时自动暂停并打开菜单。手柄断开时始终会暂停。"), S.bFocusPause);
			FRow& R = Add(FRow::Act, TEXT("恢复默认显示"), TEXT("把这一页全部改回出厂设置。")); R.Val = [] { return FString(); }; R.Go = [this, &S] { const FSASettings D; S.Fov = D.Fov; S.CamDist = D.CamDist; S.bHud = D.bHud; S.bMini = D.bMini; S.UiScale = D.UiScale; S.bContrast = D.bContrast; S.bBlur = D.bBlur; S.bSpeedCam = D.bSpeedCam; S.bFocusPause = D.bFocusPause; Touch(); };
		}
	}

	// ---------------------------------------------------------------- 操作

	void Move(int32 D)
	{
		if (Dlg) { DlgSel = 1 - DlgSel; return; } if (Page == Main) { MainSel = (MainSel + D + NMain()) % NMain(); return; } if (Page != Set || !Rows.Num()) return;
		const int32 N = Rows.Num(), St = D < 0 ? -1 : 1; int32 I = D ? (Sel + D + N) % N : Sel; for (int32 K = 0; K < N && Rows[I].Kind == FRow::Head; ++K) I = (I + St + N) % N; Sel = I; bFollow = true;
	}
	void StepRow(int32 D) { if (Rows.IsValidIndex(Sel) && !Rows[Sel].IsOff() && Rows[Sel].Step) Rows[Sel].Step(D); }
	void Accept()
	{
		if (Dlg == Quit) { if (DlgSel == 0) { UE_LOG(LogTemp, Display, TEXT("SA_MENU 玩家退出")); UKismetSystemLibrary::QuitGame(M, M->Player(), EQuitPreference::Quit, false); } Dlg = None; return; }
		if (Dlg == Video) { M->EndVideo(DlgSel == 0); return; }
		if (Page == Help || Page == About) { Back(); return; }
		if (Page == Main)
		{
			USAMenu* X = M; if (Shut(MainSel)) return; switch (MainSel) { case 0: X->Close(); return; case 1: X->Close(); if (ASAGameMode* G = X->Game()) G->ResetCar(); return; case 2: X->Close(); if (ASAGameMode* G = X->Game()) G->OpenGarage(); return; case 3: Go(Set); return; case 4: Go(Help); return; case 5: X->Close(); if (auto* Mp = X->GetWorld()->GetSubsystem<USAMap>()) Mp->Open(); return; case 6: X->Close(); if (USARace* R = USARace::Of(X)) R->OpenPage(); return; case 7: X->Close(); if (auto* A = X->GetWorld()->GetSubsystem<USAAttract>()) A->Back(); return; case 8: Go(About); return; default: Dlg = Quit; DlgSel = 1; return; }
		}
		if (!Rows.IsValidIndex(Sel) || Rows[Sel].IsOff()) return; if (Rows[Sel].Go) Rows[Sel].Go(); else if (Rows[Sel].Step) Rows[Sel].Step(2);
	}
	void Back() { if (Dlg == Quit) Dlg = None; else if (Dlg == Video) M->EndVideo(false); else if (Cap >= 0) Cap = -1; else if (Page == Main) M->Close(); else Page = Main; }
	void Capture(const FKey& K)
	{
		FSASettings& S = FSASettings::Get(); if (K == EKeys::Escape || K == EKeys::Gamepad_FaceButton_Right || K == EKeys::Gamepad_Special_Right) { Cap = -1; return; }
		if (K.IsGamepadKey()) { CapMsg = TEXT("这里只改键盘按键，Esc 取消"); return; } if (FSASettings::Fixed(K)) { Dup = FKey(); CapMsg = FString::Printf(TEXT("%s 有固定用途，请换一个键"), *KeyText(K)); return; }
		int32 J = -1; for (int32 I = 0; I < int32(ESAKey::Num); ++I) if (I != Cap && S.Key[I] == K) J = I;
		if (J >= 0 && Dup != K) { Dup = K; CapMsg = FString::Printf(TEXT("%s 已用于“%s”。再按一次 %s 互换两个键，或按其他键。"), *KeyText(K), KeyName[J], *KeyText(K)); return; }
		if (J >= 0) S.Key[J] = S.Key[Cap]; const bool b = S.Key[Cap] != K; S.Key[Cap] = K; Cap = -1; if (b) Touch();
	}
	void Key(const FKey& K, bool bRep)
	{
		if (Cap >= 0) { if (!bRep) Capture(K); return; } bPad = K.IsGamepadKey(); auto Is = [&](std::initializer_list<FKey> L) { for (const FKey& X : L) if (X == K) return true; return false; };
		if (Is({ EKeys::Up, EKeys::W, EKeys::Gamepad_DPad_Up, EKeys::Gamepad_LeftStick_Up })) Move(-1); else if (Is({ EKeys::Down, EKeys::S, EKeys::Gamepad_DPad_Down, EKeys::Gamepad_LeftStick_Down })) Move(1);
		else if (const bool L = Is({ EKeys::Left, EKeys::A, EKeys::Gamepad_DPad_Left, EKeys::Gamepad_LeftStick_Left }); L || Is({ EKeys::Right, EKeys::D, EKeys::Gamepad_DPad_Right, EKeys::Gamepad_LeftStick_Right })) { if (Dlg) Move(1); else if (Page == Set) StepRow(L ? -1 : 1); }
		else if (bRep) return;
		else if (Is({ EKeys::Enter, EKeys::SpaceBar, EKeys::Gamepad_FaceButton_Bottom })) Accept(); else if (Is({ EKeys::Escape, EKeys::BackSpace, EKeys::Gamepad_FaceButton_Right })) Back(); else if (K == EKeys::Gamepad_Special_Right) { if (Dlg != None) Back(); else M->Close(); }
		else if (Page == Set && !Dlg) { if (Is({ EKeys::Q, EKeys::Gamepad_LeftShoulder })) Go(Set, (Tab + 4) % 5); else if (Is({ EKeys::E, EKeys::Tab, EKeys::Gamepad_RightShoulder })) Go(Set, (Tab + 1) % 5); }
	}

	const FHit* At(const FGeometry& G, const FPointerEvent& E) const { const FVector2f P = FVector2f(G.AbsoluteToLocal(E.GetScreenSpacePosition())) / Un; for (int32 I = Hits.Num() - 1; I >= 0; --I) { const FHit& H = Hits[I]; if (P.X >= H.X && P.X < H.X + H.W && P.Y >= H.Y && P.Y < H.Y + H.H) return &H; } return nullptr; }
	void Pull(const FGeometry& G, const FPointerEvent& E) { for (const FHit& H : Hits) if (H.Kind == FHit::Bar && H.I == Drag && Rows.IsValidIndex(Drag)) { const float X = (FVector2f(G.AbsoluteToLocal(E.GetScreenSpacePosition())) / Un).X; const FHit C = H; Rows[Drag].Set(FMath::Clamp((X - C.X) / C.W, 0.f, 1.f)); return; } }
	virtual FReply OnMouseMove(const FGeometry& G, const FPointerEvent& E) override
	{
		if (M->RealMouseOff()) return FReply::Handled();   // 走查时不理会桌上真实的鼠标，否则悬停会改掉选中项
		if (Drag >= 0) { Pull(G, E); return FReply::Handled(); } if (E.GetCursorDelta().IsNearlyZero() || Cap >= 0) return FReply::Handled(); bPad = false;
		if (const FHit* H = At(G, E)) { if (H->Kind == FHit::Dlg) DlgSel = H->I; else if (Page == Main && H->Kind == FHit::Row) MainSel = H->I; else if (H->Kind <= FHit::Bar) { Sel = H->I; bFollow = false; } } return FReply::Handled();
	}
	virtual FReply OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E) override
	{
		if (M->RealMouseOff() || E.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Handled(); if (Cap >= 0) { Cap = -1; return FReply::Handled(); } const FHit* P = At(G, E); if (!P) return FReply::Handled(); const FHit H = *P; bPad = false; bFollow = false;
		switch (H.Kind)
		{
		case FHit::Dlg: DlgSel = H.I; Accept(); break; case FHit::Tab: Go(Set, H.I); break; case FHit::Back: Back(); break;
		case FHit::Prev: case FHit::Next: Sel = H.I; StepRow(H.Kind == FHit::Prev ? -1 : 1); break;
		case FHit::Bar: Sel = H.I; if (!Rows[Sel].IsOff()) { Drag = Sel; Pull(G, E); return FReply::Handled().CaptureMouse(SharedThis(this)); } break;
		default: if (Page == Main) { MainSel = H.I; Accept(); } else { Sel = H.I; if (Rows[Sel].Kind == FRow::Act || Rows[Sel].Kind == FRow::Bind) Accept(); }
		}
		return FReply::Handled();
	}
	virtual FReply OnMouseButtonDoubleClick(const FGeometry& G, const FPointerEvent& E) override { return OnMouseButtonDown(G, E); }
	virtual FReply OnMouseButtonUp(const FGeometry&, const FPointerEvent&) override { if (Drag >= 0) { Drag = -1; FSASettings::Get().Save(); return FReply::Handled().ReleaseMouseCapture(); } return FReply::Handled(); }
	virtual FReply OnMouseWheel(const FGeometry&, const FPointerEvent& E) override { if (Page == Set && !Dlg && Cap < 0) { bFollow = false; First = FMath::Clamp(First - FMath::RoundToInt(E.GetWheelDelta()) * 2, 0, FMath::Max(Rows.Num() - Shown, 0)); } return FReply::Handled(); }
	virtual FCursorReply OnCursorQuery(const FGeometry&, const FPointerEvent&) const override { return FCursorReply::Cursor(EMouseCursor::Default); }

	// ---------------------------------------------------------------- 绘制

	struct FPen
	{
		FSlateWindowElementList& O; const FGeometry& G; int32 L; float U; UFont* F;
		FPaintGeometry At(float X, float Y, float W, float H) const { return G.ToPaintGeometry(FVector2f(W * U, H * U), FSlateLayoutTransform(FVector2f(X * U, Y * U))); }
		void Box(float X, float Y, float W, float H, const FLinearColor& C) { FSlateDrawElement::MakeBox(O, ++L, At(X, Y, W, H), FCoreStyle::Get().GetBrush("GenericWhiteBox"), ESlateDrawEffect::None, C); }
		void Pill(float X, float Y, float W, float H, const FLinearColor& C) { const FSlateRoundedBoxBrush B(FLinearColor::White, float(FMath::Min(W, H) * .5f * U)); FSlateDrawElement::MakeBox(O, ++L, At(X, Y, W, H), &B, ESlateDrawEffect::None, C); }
		void Ring(float Cx, float Cy0, float R, const FLinearColor& C) { Pill(Cx - R, Cy0 - R, R * 2, R * 2, C); Pill(Cx - R + 3, Cy0 - R + 3, R * 2 - 6, R * 2 - 6, FLinearColor(Ink.R, Ink.G, Ink.B, 1)); }
		FSlateFontInfo Font(float S) const { return FSlateFontInfo(F, FMath::Max(S * U * FMath::Clamp(FSASettings::Get().UiScale, .9f, 1.2f), 6.f), TEXT("Bold")); }
		FVector2f Size(const FString& T, float S) const { return FVector2f(FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(T, Font(S))) / U; }
		/** Y 为文字中线；A 为对齐：0 左 .5 中 1 右。返回宽度 */
		float Text(const FString& T, float X, float Y, float S, const FLinearColor& C, float A = 0) { const FVector2f Z = Size(T, S); FSlateDrawElement::MakeText(O, ++L, At(X - Z.X * A, Y - Z.Y * .5f, Z.X + 4, Z.Y), T, Font(S), ESlateDrawEffect::None, C); return Z.X; }
		/** 中文按字换行，英文与数字按词换行，标点不落在行首。返回末行下沿 */
		float Wrap(const FString& T, float X, float Y, float W, float S, float Lh, const FLinearColor& C)
		{
			FString Ln; auto Out = [&] { Text(Ln.TrimEnd(), X, Y, S, C); Y += Lh; Ln.Reset(); }; auto Word = [](TCHAR Ch) { return Ch < 128 && (FChar::IsAlnum(Ch) || Ch == '%' || Ch == '.'); };
			for (int32 I = 0; I < T.Len();)
			{
				if (T[I] == '\n') { Out(); ++I; continue; } int32 J = I + 1; if (Word(T[I])) while (J < T.Len() && Word(T[J])) ++J; const FString K = T.Mid(I, J - I);
				if (!Ln.IsEmpty() && Size(Ln + K, S).X > W && !FString(TEXT("，。、；：”）")).Contains(K)) Out(); Ln += K; I = J;
			}
			if (!Ln.IsEmpty()) Out(); return Y;
		}
	};
	void Hit(FHit::EKind K, int32 I, float X, float Y, float W, float H) const { Hits.Add({ K, I, X, Y, W, H }); }

	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& O, int32 L, const FWidgetStyle&, bool) const override
	{
		Hits.Reset(); const FVector2f Z = FVector2f(G.GetLocalSize()); if (!M || !M->Font || Z.Y < 50) return L;
		const float Asp = Z.X / Z.Y; Un = Asp < 1.3f ? Z.X / 1404.f : Z.Y / 1080.f;   // 比 4:3 更窄时改按宽度缩放
		FPen P{ O, G, L, Un, M->Font }; const float W = Z.X / Un, H = Z.Y / Un; const bool bNar = W < 1700; const float Mr = bNar ? 64 : 140, Bw = FMath::Min(W - Mr * 2, 1640.f), X0 = (W - Bw) * .5f; const double T = FPlatformTime::Seconds(); const float Dt = FMath::Clamp(float(T - Last), 0.f, .1f); Last = T;
		const bool bLit = Page == Set && Tab == 0 && Rows.IsValidIndex(Sel) && Rows[Sel].Label == TEXT("亮度") && !Dlg; P.Box(0, 0, W, H, Ink.CopyWithNewOpacity(bLit ? .1f : FSASettings::Get().bContrast ? .94f : .76f));
		if (Page == Main) PaintMain(P, W, H, X0, Dt); else if (Page == Set) PaintSet(P, H, X0, Bw, bNar); else if (Page == Help) PaintHelp(P, H, X0, Bw); else PaintAbout(P, H, X0, Bw);
		if (Dlg) PaintDlg(P, W, H); return P.L;
	}

	/** 底部操作提示，随最近使用的设备切换。返回项可点 */
	void Foot(FPen& P, float X, float H, std::initializer_list<const TCHAR*> Key, std::initializer_list<const TCHAR*> Pad) const
	{
		const auto& Q = bPad ? Pad : Key; const float Y = H - 56; for (auto I = Q.begin(); I + 1 < Q.end(); I += 2)
		{
			const float A = X, Kw = P.Size(I[0], 15).X + 20; P.Box(X, Y - 16, Kw, 32, FLinearColor(1, 1, 1, .14f)); P.Text(I[0], X + 10, Y, 15, Wh); X += Kw + 10; X += P.Text(I[1], X, Y, 15, Gr) + 34; if (!FCString::Strcmp(I[1], TEXT("返回")) || !FCString::Strcmp(I[1], TEXT("继续游戏"))) Hit(FHit::Back, 0, A - 8, Y - 26, X - A - 14, 52);
		}
	}

	/** 主页：轻轨线路图。每一项是一个站，选中处停着列车 */
	void PaintMain(FPen& P, float W, float H, float X0, float Dt) const
	{
		P.Text(TEXT("速度觉醒"), X0, 158, 50, Wh); P.Text(M->Why.IsEmpty() ? FString(TEXT("重庆 · 李子坝   已暂停")) : M->Why, X0 + 3, 226, 18, M->Why.IsEmpty() ? Cy : Am);
		if (const USARace* R = USARace::Of(M); R && M->Game() && !M->Game()->bAttract) P.Text(R->Status(), X0 + 3, 264, 16, Gr);
		const float Y0 = 368, St = FMath::Min(88.f, 560.f / (NMain() - 1)), Rx = X0 + 14; Slide = FMath::FInterpTo(Slide, float(MainSel), Dt, 18.f); P.Box(Rx - 2, Y0, 4, St * (NMain() - 1), FLinearColor(1, 1, 1, .28f));
		for (int32 I = 0; I < NMain(); ++I)
		{
			const float Y = Y0 + I * St; const bool b = I == MainSel; P.Ring(Rx, Y, 10, b ? Mg : Gr); const float Nw = P.Text(MainName(I), X0 + 58, Y, 29, Shut(I) ? Gr.CopyWithNewOpacity(.35f) : b ? Wh : Gr.CopyWithNewOpacity(.8f)); if (b) P.Text(Shut(I) ? TEXT("进入驾驶后可用") : MainNote(I), X0 + 58 + Nw + 26, Y + 3, 15, Cy);   /* 说明放右侧：项数多、行距小，放下面会压到下一项 */ Hit(FHit::Row, I, X0 - 20, Y - St * .5f, 620, St);
		}
		const float Yt = Y0 + Slide * St; P.Pill(Rx - 11, Yt - 27, 22, 54, Mg); P.Box(Rx - 6, Yt - 15, 12, 10, Ink.CopyWithNewOpacity(.75f)); P.Box(Rx - 6, Yt + 5, 12, 10, Ink.CopyWithNewOpacity(.75f));
		Foot(P, X0, H, { TEXT("↑↓"), TEXT("选择"), TEXT("回车"), TEXT("确认"), TEXT("Esc"), TEXT("继续游戏") }, { TEXT("左摇杆"), TEXT("选择"), TEXT("A"), TEXT("确认"), TEXT("B"), TEXT("继续游戏") });
	}

	void PaintSet(FPen& P, float H, float X0, float Bw, bool bNar) const
	{
		const float Rw = bNar ? Bw : 1080, Top = 246, Bot = bNar ? H - 236 : H - 112; P.Text(TEXT("设置"), X0, 84, 34, Wh);
		const float Tw = 170, Ly = 206; P.Box(X0, Ly - 2, Rw, 4, FLinearColor(1, 1, 1, .28f));   // 分页也是一段线路
		for (int32 I = 0; I < 5; ++I) { const float X = X0 + 50 + I * Tw; const bool b = I == Tab; P.Text(TabName[I], X, 166, 21, b ? Wh : Gr.CopyWithNewOpacity(.8f), .5f); if (b) { P.Pill(X - 27, Ly - 11, 54, 22, Mg); P.Box(X - 15, Ly - 6, 10, 12, Ink.CopyWithNewOpacity(.75f)); P.Box(X + 5, Ly - 6, 10, 12, Ink.CopyWithNewOpacity(.75f)); } else P.Ring(X, Ly, 10, Gr); if (!Dlg) Hit(FHit::Tab, I, X - Tw * .5f, 136, Tw, 90); }
		auto Rh = [this](int32 I) { return Rows[I].Kind == FRow::Head ? 54.f : 50.f; }; auto Fit = [&](int32 A) { float Y = Top + 12; int32 I = A; while (I < Rows.Num() && Y + Rh(I) <= Bot - 8) Y += Rh(I++); return I; };
		int32& F = const_cast<SSAMenu*>(this)->First; F = FMath::Clamp(F, 0, FMath::Max(Rows.Num() - 1, 0)); if (bFollow && Rows.Num()) { const int32 Up = Sel > 0 && Rows[Sel - 1].Kind == FRow::Head ? Sel - 1 : Sel; if (F > Up) F = Up; while (F < Sel && Fit(F) <= Sel) ++F; } while (F > 0 && Fit(F - 1) >= Rows.Num()) --F;
		const int32 End = Fit(F); Shown = End - F; float Y = Top + 12, Ph = 24; if (Shown < Rows.Num()) Ph = Bot - Top; else for (int32 I = 0; I < Rows.Num(); ++I) Ph += Rh(I); P.Box(X0, Top, Rw, Ph, Ink.CopyWithNewOpacity(.62f)); const float Vx = X0 + Rw - 440, Vw = 410;
		for (int32 I = F; I < End; ++I)
		{
			const FRow& R = Rows[I]; const float Rh0 = Rh(I), C = Y + Rh0 * .5f; Y += Rh0; if (R.Kind == FRow::Head) { P.Text(R.Label, X0 + 24, C + 5, 15, Cy); continue; }
			const bool b = I == Sel, bOff = R.IsOff(), bCap = Cap >= 0 && R.Key == Cap; if (b) { P.Box(X0, C - 24, Rw, 48, Mg.CopyWithNewOpacity(bOff ? .16f : .34f)); P.Box(X0, C - 24, 5, 48, Mg); } if (!Dlg) Hit(FHit::Row, I, X0, C - 25, Rw, 50);
			const FLinearColor Lc = bOff ? Dim : b ? Wh : Gr, Vc = bOff ? Dim : b ? Wh : Cy; P.Text(R.Label, X0 + 24, C, 18, Lc); const FString V = R.Val ? R.Val() : FString();
			if (R.Kind == FRow::Choice) { P.Text(bOff && R.Label == TEXT("植被") ? FString(TEXT("当前版本不可调")) : V, Vx + Vw * .5f, C, 18, Vc, .5f); if (b && !bOff) { P.Text(TEXT("‹"), Vx + 18, C - 2, 24, Wh, .5f); P.Text(TEXT("›"), Vx + Vw - 18, C - 2, 24, Wh, .5f); } if (!Dlg && !bOff) { Hit(FHit::Prev, I, Vx, C - 25, Vw * .5f, 50); Hit(FHit::Next, I, Vx + Vw * .5f, C - 25, Vw * .5f, 50); } }
			else if (R.Kind == FRow::Slide && bOff) P.Text(V, Vx + Vw * .5f, C, 17, Gr, .5f);
			else if (R.Kind == FRow::Slide) { const float Bx = Vx + 14, Bl = 290, Fr = R.Frac(); P.Box(Bx, C - 3, Bl, 6, FLinearColor(1, 1, 1, .22f)); P.Box(Bx, C - 3, Bl * Fr, 6, b ? Mg : Cy); P.Pill(Bx + Bl * Fr - 6, C - 13, 12, 26, Wh); P.Text(V, Vx + Vw - 8, C, 18, Vc, 1); if (!Dlg) Hit(FHit::Bar, I, Bx, C - 24, Bl, 48); }
			else if (R.Kind == FRow::Bind) { P.Box(Vx + 105, C - 18, 200, 36, bCap ? Am.CopyWithNewOpacity(.9f) : FLinearColor(1, 1, 1, b ? .2f : .1f)); P.Text(bCap ? TEXT("按键…") : V, Vx + Vw * .5f, C, 17, bCap ? Ink : Vc, .5f); }
			else if (b && !bOff) P.Text(TEXT("回车"), Vx + Vw * .5f, C, 15, Wh, .5f);
		}
		if (Shown < Rows.Num()) { const float Bh = Bot - Top, N = Rows.Num(); P.Box(X0 + Rw - 5, Top, 3, Bh, FLinearColor(1, 1, 1, .15f)); P.Box(X0 + Rw - 6, Top + Bh * F / N, 5, Bh * Shown / N, Cy); }
		// 说明栏：宽屏在右侧，窄屏在列表下方
		if (Rows.IsValidIndex(Sel) && Rows[Sel].Kind != FRow::Head)
		{
			const FRow& R = Rows[Sel]; const bool bC = Cap >= 0; const FString Nt = bC ? CapMsg : R.Note; const FLinearColor Nc = bC ? Am : Gr;
			if (bNar) { P.Box(X0, Bot + 10, Rw, 116, Ink.CopyWithNewOpacity(.62f)); P.Wrap(Nt, X0 + 24, Bot + 34, Rw - 48, 15, 29, Nc); }
			else { const float X = X0 + Rw + 44, Nw = Bw - Rw - 68; P.Box(X - 24, Top, Bw - Rw - 20, 250, Ink.CopyWithNewOpacity(.62f)); P.Box(X - 24, Top, 4, 44, bC ? Am : Mg); P.Text(R.Label, X, Top + 21, 20, Wh); P.Wrap(Nt, X, Top + 78, Nw, 16, 34, Nc); }
		}
		Foot(P, X0, H, { TEXT("↑↓"), TEXT("选择"), TEXT("←→"), TEXT("调节"), TEXT("Q E"), TEXT("换页"), TEXT("Esc"), TEXT("返回") }, { TEXT("左摇杆"), TEXT("选择与调节"), TEXT("LB RB"), TEXT("换页"), TEXT("A"), TEXT("确认"), TEXT("B"), TEXT("返回") });
	}

	void PaintHelp(FPen& P, float H, float X0, float Bw) const
	{
		P.Text(TEXT("操作说明"), X0, 84, 34, Wh); const FSASettings& S = FSASettings::Get(); float Y = 150; P.Box(X0, Y - 16, Bw, 734, Ink.CopyWithNewOpacity(.62f)); const float A = X0 + 24, B = X0 + Bw * .36f, C = X0 + Bw * .70f; P.Text(TEXT("操作"), A, Y + 8, 16, Cy); P.Text(TEXT("键盘"), B, Y + 8, 16, Cy); P.Text(TEXT("手柄"), C, Y + 8, 16, Cy); Y += 48; int32 N = 0;
		const float Lh = FMath::Min(34.f, 664.f / (int32(ESAKey::Num) + 3)); auto Ln = [&](const FString& X, const FString& K, const FString& D) { if (N++ % 2 == 0) P.Box(X0, Y - Lh * .5f, Bw, Lh, FLinearColor(1, 1, 1, .05f)); P.Text(X, A, Y, 16, Gr); P.Text(K, B, Y, 16, Wh); P.Text(D, C, Y, 16, Wh); Y += Lh; };
		for (int32 I = 0; I < int32(ESAKey::Num); ++I) Ln(KeyName[I], KeyText(S.Key[I]), PadName[I]); Ln(TEXT("转动视角"), S.bMouseView ? TEXT("方向键、鼠标或触控板") : TEXT("方向键"), TEXT("右摇杆")); Ln(TEXT("车库"), TEXT("G"), TEXT("菜单里进入，B 离开")); Ln(TEXT("菜单"), TEXT("Esc"), TEXT("Start"));
		P.Wrap(TEXT("没有辅助驾驶。键盘：按住转向键逐渐打满，松开立即归零；车速越高，能打的角度越小，越好微调。手柄：摇杆推多少打多少，松开归零。\n视角：松开方向键或右摇杆立即回正；鼠标、触控板停 2 秒后回正。按住后视键时看正后方。"), X0 + 24, 904, Bw - 48, 16, 34, Am);
		Foot(P, X0, H, { TEXT("Esc"), TEXT("返回") }, { TEXT("B"), TEXT("返回") });
	}

	/** 关于与版权：署名文字按各数据与组件的官方许可原文 */
	void PaintAbout(FPen& P, float H, float X0, float Bw) const
	{
		P.Text(TEXT("关于与版权"), X0, 84, 34, Wh); FString Ver; GConfig->GetString(TEXT("/Script/EngineSettings.GeneralProjectSettings"), TEXT("ProjectVersion"), Ver, GGameIni); P.Text(TEXT("速度觉醒  ") + Ver, X0 + Bw, 88, 18, Cy, 1); P.Box(X0, 134, Bw, H - 134 - 100, Ink.CopyWithNewOpacity(.62f)); float Y = 164; const float A = X0 + 24, W = Bw - 48;
		struct FNote { const TCHAR *T, *S; }; static const FNote N[] = {
			{ TEXT("地图数据"), TEXT("Map data from OpenStreetMap  ·  openstreetmap.org/copyright\n道路、建筑轮廓与水系来自 OpenStreetMap，按开放数据库许可（Open Database License，ODbL）提供。") },
			{ TEXT("地形高程"), TEXT("produced using Copernicus WorldDEM-30 © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.\nThe organisations in charge of the Copernicus programme by law or by delegation do not incur any liability for any use of the Copernicus WorldDEM-30.") },
			{ TEXT("游戏引擎"), TEXT("速度觉醒 uses Unreal® Engine. Unreal® is a trademark or registered trademark of Epic Games, Inc. in the United States of America and elsewhere.\nUnreal® Engine, Copyright 1998 – 2026, Epic Games, Inc. All rights reserved.") },
			{ TEXT("字体与随包组件"), TEXT("Portions of this software are copyright © 2025 The FreeType Project (https://freetype.org). All rights reserved.\nRoboto、Droid Sans Fallback（Apache License 2.0）、Noto（SIL Open Font License 1.1）、Ogg Vorbis、ICU、oneTBB、MoltenVK、ONNX Runtime 等组件的许可全文在程序包内的 Licenses 文件夹。") } };
		for (const FNote& X : N) { P.Text(X.T, A, Y, 18, Cy); Y = P.Wrap(X.S, A, Y + 34, W * .93f, 15, 27, Gr) + 20; }   /* 长行西文按缩放后的字号画出来比量的宽约 5% */
		Foot(P, X0, H, { TEXT("Esc"), TEXT("返回") }, { TEXT("B"), TEXT("返回") });
	}

	void PaintDlg(FPen& P, float W, float H) const
	{
		Hits.Reset(); P.Box(0, 0, W, H, Ink.CopyWithNewOpacity(.6f)); const float Dw = 760, Dh = 316, X = (W - Dw) * .5f, Y = (H - Dh) * .5f; P.Box(X, Y, Dw, Dh, FLinearColor(.010f, .014f, .024f, .97f)); P.Box(X, Y, Dw, 4, Mg); const bool q = Dlg == Quit;
		P.Text(q ? TEXT("退出游戏？") : TEXT("保留这个显示设置吗？"), X + 48, Y + 70, 27, Wh); P.Text(q ? FString(TEXT("回到桌面。没跑完的赛事不会保留，成绩与设置已经保存。")) : FString::Printf(TEXT("%d 秒后自动还原。回车保留，Esc 还原。"), FMath::Max(FMath::CeilToInt32(M->VideoEnd - FPlatformTime::Seconds()), 0)), X + 48, Y + 134, 17, q ? Gr : Am);
		const TCHAR* N[] = { q ? TEXT("退出") : TEXT("保留"), q ? TEXT("留在游戏") : TEXT("还原") }; for (int32 I = 0; I < 2; ++I) { const float Bx = X + 48 + I * 344, By = Y + 206; const bool b = I == DlgSel; P.Box(Bx, By, 320, 62, b ? Mg.CopyWithNewOpacity(.8f) : FLinearColor(1, 1, 1, .1f)); P.Text(N[I], Bx + 160, By + 31, 20, b ? Wh : Gr, .5f); Hit(FHit::Dlg, I, Bx, By, 320, 62); }
	}
};

// ---------------------------------------------------------------- 子系统

bool USAMenu::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && !FSASettings::Auto() && Super::ShouldCreateSubsystem(Outer); }
int32 USAMenu::RowOf(const FString& Name) { for (int32 I = 0; I < SSAMenu::NMain(); ++I) if (Name == SSAMenu::MainName(I)) return I; return 0; }
ASAGameMode* USAMenu::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
APlayerController* USAMenu::Player() const { return GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr; }

void USAMenu::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!FSlateApplication::IsInitialized() || !Game()) return; Font = LoadObject<UFont>(nullptr, TEXT("/Engine/EngineFonts/Roboto.Roboto"));
	const TSharedRef<FSAMenuIn> P = MakeShared<FSAMenuIn>(); P->M = this; In = P; FSlateApplication::Get().RegisterInputPreProcessor(In);
	Dyn0 = CVar(TEXT("r.DynamicRes.OperationMode")); Sp0 = CVar(TEXT("r.ScreenPercentage")); Min0 = CVar(TEXT("r.DynamicRes.MinScreenPercentage")); Max0 = CVar(TEXT("r.DynamicRes.MaxScreenPercentage"));
	{	/* 旧存档的分辨率和比例按缩放后的点数记，现在按真实像素：换算成同样的渲染量，否则高分屏要多渲染 4 倍像素 */
		FSASettings& Q = FSASettings::Get(); if (Q.bOldPx) { Q.bOldPx = false; const float Dp = FPlatformApplicationMisc::GetDPIScaleFactorAtPoint(0, 0); if (Dp > 1.4f) { if (Q.RenderScale > 0) Q.RenderScale = FMath::Clamp(FMath::RoundToFloat(Q.RenderScale / Dp / 10) * 10, 40.f, 100.f); Q.ResX = FMath::RoundToInt32(Q.ResX * Dp); Q.ResY = FMath::RoundToInt32(Q.ResY * Dp); } Q.Save(); }
	}
	ApplyImage();
	FString S; if (FParse::Value(FCommandLine::Get(), TEXT("SAMenuShot="), S, false)) S.ParseIntoArray(Pages, TEXT(",")); FParse::Value(FCommandLine::Get(), TEXT("SAMenuTest="), TestName);
}
void USAMenu::Deinitialize() { if (Ui) { if (GEngine && GEngine->GameViewport) GEngine->GameViewport->RemoveViewportWidgetContent(Ui.ToSharedRef()); Ui.Reset(); } FSASettings::Get().bMenuOpen = false; if (In && FSlateApplication::IsInitialized()) FSlateApplication::Get().UnregisterInputPreProcessor(In); In.Reset(); Super::Deinitialize(); }

void USAMenu::Open()
{
	APlayerController* PC = Player(); ASAGameMode* G = Game(); UGameViewportClient* V = GetWorld()->GetGameViewport(); if (Ui || !PC || !V || !G || !G->Car || G->Car->bGarage || G->WarmAt > 0) return;
	auto& C = G->Car->Chassis->Cmd; C.KeySteer = C.KeyThrottle = C.KeyBrake = C.PadSteer = C.PadThrottle = C.PadBrake = 0; C.Shift = 0; PC->FlushPressedKeys();   // 暂停前踩着的踏板全部松开，恢复后不会残留
	bOldCursor = PC->ShouldShowMouseCursor(); FInputModeGameAndUI Im; Im.SetHideCursorDuringCapture(false); Im.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock); PC->SetInputMode(Im); PC->SetShowMouseCursor(true); if (AHUD* H = PC->GetHUD()) { bOldHud = H->bShowHUD; H->bShowHUD = false; }
	PC->SetPause(true); FSASettings::Get().bMenuOpen = true; Ui = SNew(SSAMenu, this); V->AddViewportWidgetContent(Ui.ToSharedRef(), 100);
}
void USAMenu::Close()
{
	if (!Ui) return; if (VideoEnd > 0) EndVideo(false); if (UGameViewportClient* V = GetWorld()->GetGameViewport()) V->RemoveViewportWidgetContent(Ui.ToSharedRef()); Ui.Reset(); Why.Empty(); FSASettings::Get().bMenuOpen = false;
	if (APlayerController* PC = Player()) { PC->SetPause(false); PC->SetInputMode(FInputModeGameOnly()); PC->SetShowMouseCursor(bOldCursor); if (AHUD* H = PC->GetHUD()) H->bShowHUD = bOldHud; }
}

bool USAMenu::OnKey(const FKey& K, bool bRepeat)
{
	if (const UGameViewportClient* V = GetWorld()->GetGameViewport(); V && V->ViewportConsole && V->ViewportConsole->ConsoleActive()) return false;
	if (Ui) { if (bRepeat && !Held.Contains(K)) return true; Held.Add(K); const TSharedRef<SSAMenu> Keep = Ui.ToSharedRef(); Keep->Key(K, bRepeat); return true; }   // 打开菜单前就按着的键不当成菜单操作
	if (bRepeat) return Held.Contains(K); Held.Remove(K); ASAGameMode* G = Game(); APlayerController* PC = Player(); if (!G || !G->Car || !PC) return false;   // 菜单里按下、关闭后还没松开的键不传给车
	if (G->Car->bGarage)   // 车库：键盘照旧由 GameMode 处理；手柄翻译成同样的键，否则进得去出不来
	{
		if (K == EKeys::Gamepad_Special_Right || K == EKeys::Gamepad_FaceButton_Right) { Held.Add(K); G->CloseGarage(); return true; }
		static const TMap<FKey, FKey> Mp = { { EKeys::Gamepad_DPad_Up, EKeys::Up }, { EKeys::Gamepad_DPad_Down, EKeys::Down }, { EKeys::Gamepad_DPad_Left, EKeys::Left }, { EKeys::Gamepad_DPad_Right, EKeys::Right }, { EKeys::Gamepad_LeftStick_Up, EKeys::Up }, { EKeys::Gamepad_LeftStick_Down, EKeys::Down }, { EKeys::Gamepad_LeftStick_Left, EKeys::Left }, { EKeys::Gamepad_LeftStick_Right, EKeys::Right }, { EKeys::Gamepad_FaceButton_Bottom, EKeys::Enter }, { EKeys::Gamepad_FaceButton_Left, EKeys::X }, { EKeys::Gamepad_FaceButton_Top, EKeys::O } };
		if (const FKey* X = Mp.Find(K)) { Held.Add(K); for (EInputEvent E : { IE_Pressed, IE_Released }) PC->InputKey(FInputKeyEventArgs::CreateSimulated(*X, E, E == IE_Pressed ? 1.f : 0.f)); return true; } return false;
	}
	if (K == EKeys::Escape || K == EKeys::Gamepad_Special_Right) { Held.Add(K); Open(); return true; } return false;
}

/** 亮度、渲染比例、垂直同步。工程配置里写死的 r.* 优先级高于 UGameUserSettings，玩家改过才用代码级强制覆盖，没改过就不碰 */
void USAMenu::ApplyImage()
{
	{	/* 动态比例的上下限按 1080p 定；输出像素更多时按像素数收小，渲染量不变，由 TSR 放大到原生 */
		const double Px = double(GSystemResolution.ResX) * GSystemResolution.ResY, K = FMath::Min(1., FMath::Sqrt(1920. * 1080. / FMath::Max(Px, 1.))); DynMin = FMath::Max(FMath::RoundToInt32(Min0 * K), 33); DynMax = FMath::Max(FMath::RoundToInt32(Max0 * K), DynMin + 5);
		if (CVar(TEXT("r.DynamicRes.MinScreenPercentage")) != DynMin || CVar(TEXT("r.DynamicRes.MaxScreenPercentage")) != DynMax) { Force(TEXT("r.DynamicRes.MinScreenPercentage"), DynMin); Force(TEXT("r.DynamicRes.MaxScreenPercentage"), DynMax); } LastPx = FIntPoint(GSystemResolution.ResX, GSystemResolution.ResY);
	}
	const FSASettings& S = FSASettings::Get(); if (!GEngine) return; if (!FMath::IsNearlyEqual(GEngine->DisplayGamma, S.Gamma, .01f)) GEngine->DisplayGamma = S.Gamma; const UGameUserSettings* U = GEngine->GetGameUserSettings();
	const float Op = S.RenderScale > 0 ? 0.f : float(Dyn0), Sp = S.RenderScale > 0 ? S.RenderScale : Sp0; if (CVar(TEXT("r.DynamicRes.OperationMode")) != Op || CVar(TEXT("r.ScreenPercentage")) != Sp) { Force(TEXT("r.DynamicRes.OperationMode"), Op); Force(TEXT("r.ScreenPercentage"), Sp); GEngine->SetDynamicResolutionUserSetting(U && U->IsDynamicResolutionEnabled()); }
	/* 抗锯齿最高档按输出的 2 倍边长存历史画面，高分屏上是 2400 万像素：输出超过 300 万像素时按 1 倍存，屏幕本身的像素密度已经够细 */
	if (U) Force(TEXT("r.TSR.History.ScreenPercentage"), U->GetAntiAliasingQuality() >= 3 && double(GSystemResolution.ResX) * GSystemResolution.ResY < 3e6 ? 200.f : 100.f);
	if (U) Force(TEXT("r.VSync"), U->IsVSyncEnabled() ? 1.f : 0.f); if (GEngine->GameViewport) GEngine->GameViewport->EngineShowFlags.SetMotionBlur(S.bBlur);
}
void USAMenu::VideoNow(FIntPoint& Res, int32& Mode) { Res = FIntPoint(GSystemResolution.ResX, GSystemResolution.ResY); Mode = int32(GSystemResolution.WindowMode); }
/** 屏幕尺寸与可用区。独占全屏会换显示模式，引擎这时报的“桌面”是当前模式而不是屏幕本身：独占期间和刚退出的 2 秒内沿用之前记下的 */
const FDisplayMetrics& USAMenu::Screen(bool bBoot)
{
	static FDisplayMetrics D; static double Ex = -10; const double T = FPlatformTime::Seconds();
	if (bBoot) { FDisplayMetrics::RebuildDisplayMetrics(D); return D; } if (GSystemResolution.WindowMode == EWindowMode::Fullscreen) Ex = T;
	if (T - Ex > 2 || D.PrimaryDisplayWidth <= 0) FSlateApplication::Get().GetCachedDisplayMetrics(D); return D;
}
FIntPoint USAMenu::Desk() { const FDisplayMetrics& D = Screen(); return FIntPoint(D.PrimaryDisplayWidth, D.PrimaryDisplayHeight); }
/** 窗口放得进屏幕可用区（去掉菜单栏、程序坞和标题栏）的最大尺寸，长宽比不变 */
FIntPoint USAMenu::FitWindow(FIntPoint R)
{
	const FPlatformRect& W = Screen().PrimaryDisplayWorkAreaRect; const int32 Wx = W.Right - W.Left, Wy = W.Bottom - W.Top - FMath::RoundToInt32(32 * FPlatformApplicationMisc::GetDPIScaleFactorAtPoint(0, 0)); if (Wx < 640 || Wy < 400 || (R.X <= Wx && R.Y <= Wy)) return R;
	const double K = FMath::Min(double(Wx) / R.X, double(Wy) / R.Y); return FIntPoint(int32(R.X * K) & ~1, int32(R.Y * K) & ~1);
}
void USAMenu::SetVideo(FIntPoint Res, int32 Mode) { UGameUserSettings* U = GEngine->GetGameUserSettings(); if (Mode == 2) Res = FitWindow(Res); if (Mode == 1 && Desk().X > 0) Res = Desk(); U->SetScreenResolution(Res); U->SetFullscreenMode(EWindowMode::Type(Mode)); U->ApplyResolutionSettings(false); }
void USAMenu::TryVideo(FIntPoint Res, int32 Mode) { VideoNow(Res0, Mode0); SetVideo(Res, Mode); VideoEnd = FPlatformTime::Seconds() + 15; }
void USAMenu::EndVideo(bool bKeep)
{
	if (VideoEnd <= 0) return; VideoEnd = 0; UGameUserSettings* U = GEngine->GetGameUserSettings(); FSASettings& S = FSASettings::Get();
	if (bKeep) { U->ConfirmVideoMode(); U->SaveSettings(); const FIntPoint R = U->GetScreenResolution(); S.ResX = R.X; S.ResY = R.Y; S.WinMode = int32(U->GetFullscreenMode()); ++S.Rev; S.Save(); } else SetVideo(Res0, Mode0);
	const TCHAR* Re = bKeep ? TEXT("已保留") : TEXT("已还原"); UE_LOG(LogTemp, Display, TEXT("SA_MENU 显示设置%s"), Re); if (Ui) { Ui->Dlg = SSAMenu::None; Ui->WantRes = bKeep ? U->GetScreenResolution() : Res0; Ui->WantMode = bKeep ? int32(U->GetFullscreenMode()) : Mode0; }
}

void USAMenu::Tick(float Dt)
{
	Super::Tick(Dt); if (!In) return; Screen();
	if (!bBoot && GFrameCounter > 5) { bBoot = true; const FSASettings& S = FSASettings::Get(); FIntPoint R; int32 Md; VideoNow(R, Md); if (S.WinMode >= 0 && S.ResX > 0 && (Md != S.WinMode || (Md != 1 && R != FIntPoint(S.ResX, S.ResY))) && !FParse::Param(FCommandLine::Get(), TEXT("ForceRes"))) SetVideo(FIntPoint(S.ResX, S.ResY), S.WinMode); }
	if (LastPx != FIntPoint(GSystemResolution.ResX, GSystemResolution.ResY)) ApplyImage();
	if (VideoEnd > 0 && FPlatformTime::Seconds() > VideoEnd) EndVideo(false); if (Pages.Num()) Shots(); else if (!TestName.IsEmpty()) Test();
}

/** -SAMenuShot=main,video,video2,audio,keys,keys2,conflict,drive,view,help,about,quit,confirm */
void USAMenu::Shots()
{
	const double T = FPlatformTime::Seconds(); if (Step >= Pages.Num() * 2) { if (T - StepT > 1.5) { FPlatformMisc::RequestExit(false); Pages.Reset(); } return; }
	if (!Ui) { static double T0 = T; static float Wait = -1; if (Wait < 0) { Wait = 12; FParse::Value(FCommandLine::Get(), TEXT("SAMenuWait="), Wait); } if (T - T0 < Wait) return; Open(); StepT = T; if (!Ui) return; }
	if (T - StepT < (Step == 0 ? 2. : .8)) return; StepT = T; const FString N = Pages[Step / 2];
	if (Step++ % 2 == 0)
	{
		SSAMenu& U = *Ui; U.Dlg = SSAMenu::None; static const TMap<FString, int32> Tb = { { TEXT("video"), 0 }, { TEXT("audio"), 1 }, { TEXT("keys"), 2 }, { TEXT("drive"), 3 }, { TEXT("view"), 4 }, { TEXT("video2"), 10 }, { TEXT("keys2"), 12 }, { TEXT("conflict"), 2 }, { TEXT("confirm"), 0 } };
		if (const int32* I = Tb.Find(N)) { U.Go(SSAMenu::Set, *I % 10); if (*I >= 10) U.Move(-1); } else if (N == TEXT("help")) U.Go(SSAMenu::Help); else if (N == TEXT("about")) U.Go(SSAMenu::About); else U.Go(SSAMenu::Main); if (N == TEXT("quit")) { U.MainSel = SSAMenu::NMain() - 1; U.Accept(); } if (N == TEXT("confirm")) { VideoEnd = T + 12; U.Dlg = SSAMenu::Video; U.DlgSel = 1; VideoNow(Res0, Mode0); } if (N == TEXT("conflict")) { U.Move(5); U.Accept(); U.Capture(EKeys::T); }
	}
	else { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/menu_%s.png"), *N), true, false); UE_LOG(LogTemp, Display, TEXT("SA_MENU 截图 %s"), *N); }
}

/** 走查：全部经 FSlateApplication 发真实按键与鼠标事件，和玩家走同一条路 */
void USAMenu::Test()
{
	const double T = FPlatformTime::Seconds(); static double T0 = T; ASAGameMode* G = Game(); APlayerController* PC = Player(); if (T - T0 < 6 || !G || !G->Car || !PC) return; FSASettings& S = FSASettings::Get(); FSlateApplication& A = FSlateApplication::Get(); UGameViewportClient* V = GetWorld()->GetGameViewport();
	auto Dn = [&](const FKey& K, bool bRep = false) { A.ProcessKeyDownEvent(FKeyEvent(K, FModifierKeysState(), 0, bRep, 0, 0)); }; auto Up = [&](const FKey& K) { A.ProcessKeyUpEvent(FKeyEvent(K, FModifierKeysState(), 0, false, 0, 0)); }; auto Tap = [&](const FKey& K, int32 N = 1) { while (N-- > 0) { Dn(K); Up(K); } };
	auto Ck = [&](const TCHAR* N, bool b) { Bad += !b; const TCHAR* R = b ? TEXT("通过") : TEXT("失败"); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T %s %s"), R, N); }; auto Row = [&](const TCHAR* L) { if (!Ui) return false; for (int32 I = 0; I < 40; ++I) { if (Ui->Rows.IsValidIndex(Ui->Sel) && Ui->Rows[Ui->Sel].Label.StartsWith(L)) return true; Tap(EKeys::Down); } return false; };
	auto Mouse = [&](FHit::EKind K, int32 I, float Fx) { if (!Ui) return false; for (const FHit& H : Ui->Hits) if (H.Kind == K && H.I == I) { const FVector2f P = FVector2f(Ui->GetCachedGeometry().LocalToAbsolute(FVector2f(H.X + H.W * Fx, H.Y + H.H * .5f) * Ui->Un)); const FPointerEvent Mv(0u, P, P - FVector2f(5, 5), TSet<FKey>(), EKeys::Invalid, 0, FModifierKeysState()), Pr(0u, P, P, TSet<FKey>{ EKeys::LeftMouseButton }, EKeys::LeftMouseButton, 0, FModifierKeysState()); bSynth = true; { const TSharedPtr<SWindow> W = V->GetWindow(); const FWidgetPath Wp = W ? FWidgetPath(W->GetHittestGrid().GetBubblePath(P, 0, false, 0)) : FWidgetPath(); if (Wp.IsValid()) { A.RoutePointerMoveEvent(Wp, Mv, false); A.RoutePointerDownEvent(Wp, Pr); A.RoutePointerUpEvent(Wp, Pr); } }   /* 引擎按桌上真实光标找窗口，走查时光标可能在别处，这里直接按窗口内的位置找控件 */ bSynth = false; return true; } return false; };
	static float Vm = 0; if (Step == 1) Vm = FMath::Max(Vm, G->Car->Kmh());
	static int32 Sub = 0; auto Pad = [&](float X) { A.ProcessAnalogInputEvent(FAnalogInputEvent(EKeys::Gamepad_RightTriggerAxis, FModifierKeysState(), 0, false, 0, 0, X)); }; static uint32 Rv = 0; static FVector P0; static EMouseCaptureMode Cm; static double Sim0 = 0; static uint64 Fr0 = 0; if (Step == 0) { if (GFrameCounter < 120) return; Fr0 = GFrameCounter; } if (T < StepT || (Step == 1 && GFrameCounter < Fr0 + 90)) return;   /* 刚启动时几秒才走几帧，按住 W 要等够帧数再判定 */ auto Wait = [&](double D) { StepT = T + D; ++Step; }; const bool bPaused = GetWorld()->IsPaused(); FString Txt; UGameUserSettings* U = GEngine->GetGameUserSettings();
	auto Done = [&] { UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 结束 失败 %d 项"), Bad); FPlatformMisc::RequestExit(false); TestName.Reset(); };
	if (TestName == TEXT("keep")) { UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 读到 TCS%d 镜头%.2f 升挡%s 降挡%s 比例%.0f 亮度%.1f 阴影%d 限帧%.0f/%.0f vsync%.0f 百分比%.0f 动态%.0f 窗口%d %dx%d"), S.bTcs, S.CamDist, *S.K(ESAKey::ShiftUp).ToString(), *S.K(ESAKey::ShiftDown).ToString(), S.RenderScale, S.Gamma, U->GetShadowQuality(), U->GetFrameRateLimit(), CVar(TEXT("t.MaxFPS")), CVar(TEXT("r.VSync")), CVar(TEXT("r.ScreenPercentage")), CVar(TEXT("r.DynamicRes.OperationMode")), S.WinMode, S.ResX, S.ResY);
		Ck(TEXT("重启后设置仍在"), S.bTcs && FMath::IsNearlyEqual(S.CamDist, 1.05f, .001f) && S.K(ESAKey::ShiftUp) == EKeys::Q && S.K(ESAKey::ShiftDown) == EKeys::E && S.RenderScale == 100); Ck(TEXT("重启后引擎画质仍在"), U->GetShadowQuality() == 2 && CVar(TEXT("t.MaxFPS")) == 60 && CVar(TEXT("r.VSync")) == 1 && CVar(TEXT("r.ScreenPercentage")) == 100 && CVar(TEXT("r.DynamicRes.OperationMode")) == 0); Ck(TEXT("车上已生效"), G->Car->Sim().tcs); Done(); return; }
	if (TestName == TEXT("clean")) { const FSASettings D; Ck(TEXT("缺存档或坏存档回到默认"), S.bTcs == D.bTcs && S.bAbs == D.bAbs && S.Assist == 2 && S.CamDist == D.CamDist && S.RenderScale == 0 && S.WinMode == -1 && S.K(ESAKey::ShiftUp) == EKeys::E); Ck(TEXT("没有存档时画质与配置一致"), CVar(TEXT("r.ScreenPercentage")) == 70 && CVar(TEXT("r.DynamicRes.OperationMode")) == 2 && CVar(TEXT("r.VSync")) == 0 && U->GetShadowQuality() == 3 && FMath::IsNearlyEqual(GEngine->DisplayGamma, 2.2f)); Done(); return; }
	if (TestName == TEXT("mode"))   // 窗口、无边框、独占全屏来回切，每次都按“保留”；要有真实窗口，不能 -RenderOffscreen
	{
		struct FGo { int32 M; FIntPoint R; bool bMouse; }; static const FGo L[] = { { 2, { 1280, 720 }, false }, { 1, { 0, 0 }, true }, { 2, { 1600, 900 }, true }, { 0, { 0, 0 }, false }, { 2, { 1280, 720 }, true }, { 0, { 1920, 1200 }, true }, { 1, { 0, 0 }, false } };
		auto Now = [&](const TCHAR* N) { FIntPoint R; int32 Md; VideoNow(R, Md); const TSharedPtr<SWindow> W = GetWorld()->GetGameViewport()->GetWindow(); const FVector2D Z = W ? FVector2D(W->GetClientSizeInScreen()) : FVector2D::ZeroVector; const FIntPoint Vz = V->Viewport ? V->Viewport->GetSizeXY() : FIntPoint(0, 0), Dk = Desk(); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T   %s 系统 %dx%d 模式%d 设置模式%d 真实窗口 %.0fx%.0f 模式%d 视口 %dx%d 桌面 %dx%d 存档 %dx%d 模式%d 想要 %dx%d 模式%d 确认框%d 剩%.0f 焦点%d 页%d 签%d 行%d 改键%d 控制台%d 倍率%.2f"), N, R.X, R.Y, Md, int32(U->GetFullscreenMode()), Z.X, Z.Y, W ? int32(W->GetWindowMode()) : -1, Vz.X, Vz.Y, Dk.X, Dk.Y, S.ResX, S.ResY, S.WinMode, Ui ? Ui->WantRes.X : 0, Ui ? Ui->WantRes.Y : 0, Ui ? Ui->WantMode : -1, Ui ? int32(Ui->Dlg) : -1, VideoEnd > 0 ? VideoEnd - T : 0, Ui && Ui->HasAnyUserFocusOrFocusedDescendants(), Ui ? int32(Ui->Page) : -1, Ui ? Ui->Tab : -1, Ui ? Ui->Sel : -1, Ui ? Ui->Cap : -9, V->ViewportConsole && V->ViewportConsole->ConsoleActive(), FPlatformApplicationMisc::GetDPIScaleFactorAtPoint(0, 0)); };
		static int32 K = 0; static FIntPoint Wr;
		if (Step == 0) { Now(TEXT("启动")); FString Q, Qw; Tap(EKeys::Escape); Tap(EKeys::Down, 3); Tap(EKeys::Enter); if (Ui) for (const FIntPoint& X : Ui->FullList) Q += FString::Printf(TEXT(" %dx%d"), X.X, X.Y); if (Ui) for (const FIntPoint& X : Ui->WinList) Qw += FString::Printf(TEXT(" %dx%d"), X.X, X.Y); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T   全屏可选%s；窗口可选%s"), *Q, *Qw); Wait(1); return; }
		if (K >= UE_ARRAY_COUNT(L)) { Done(); return; } const FGo& Q = L[K];
		if (Step % 3 == 1) { if (!Ui) { Ck(TEXT("菜单还开着"), false); Done(); return; } Row(TEXT("窗口模式")); Tap(EKeys::Left, 3); for (int32 I = 0; I < 3 && Ui->WantMode != Q.M; ++I) Tap(EKeys::Right); Wr = Q.R.X ? Q.R : Desk(); if (Q.M != 1) { Row(TEXT("分辨率")); Tap(EKeys::Left, 40); for (int32 I = 0; I < 40 && Ui->WantRes != Wr; ++I) Tap(EKeys::Right); } if (K % 2) Row(TEXT("应用"));   /* 一半直接在选项行上按回车 */
		 UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 第 %d 次 → 模式%d %dx%d 应用可按%d"), K, Q.M, Wr.X, Wr.Y, !Ui->Rows[Ui->Sel].IsOff()); Tap(EKeys::Enter); Now(TEXT("刚应用")); Wait(5); return; }
		if (Step % 3 == 2) { Now(TEXT("五秒后")); if (Q.bMouse) Ck(TEXT("鼠标点到“保留”"), Mouse(FHit::Dlg, 0, .5f)); else Tap(EKeys::Enter); Now(TEXT("按保留后")); Wait(4); return; }
		{ Now(TEXT("再过四秒")); FIntPoint R; int32 Md; VideoNow(R, Md); const TSharedPtr<SWindow> W = V->GetWindow(); Ck(*FString::Printf(TEXT("第 %d 次：窗口、系统、存档三处一致"), K), Md == Q.M && W && int32(W->GetWindowMode()) == Q.M && S.WinMode == Q.M && R == Wr && S.ResX == Wr.X && S.ResY == Wr.Y); ++K; Wait(.5); return; }
	}
	if (TestName == TEXT("res"))   // 换到 1280×720 并选“保留”；再次启动用 -SAMenuTest=res2 -ResX=1600 检查是否恢复
	{
		if (Step == 0) { Tap(EKeys::Escape); Tap(EKeys::Down, 3); Tap(EKeys::Enter); Row(TEXT("分辨率")); Tap(EKeys::Left); Row(TEXT("应用")); Tap(EKeys::Enter); Wait(2); return; }
		if (Step == 1) { Tap(EKeys::Enter); FIntPoint R; int32 Md; VideoNow(R, Md); Ck(TEXT("保留后写入存档"), R == FIntPoint(1280, 720) && S.ResX == 1280 && S.ResY == 720 && S.WinMode == 2 && Ui && Ui->Dlg == SSAMenu::None); Wait(1); return; } Done(); return;
	}
	if (TestName == TEXT("res2")) { FIntPoint R; int32 Md; VideoNow(R, Md); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 启动后 %dx%d 模式%d"), R.X, R.Y, Md); Ck(TEXT("重启后恢复保留的分辨率"), R == FIntPoint(1280, 720)); Done(); return; }
	switch (Step)
	{
	case 0: Cm = V->GetMouseCaptureMode(); A.SetAllUserFocusToGameViewport(); Ck(TEXT("启动后菜单不自动弹出"), !Ui && !bPaused && !S.bMenuOpen); Dn(EKeys::W); P0 = G->Car->GetActorLocation(); Wait(3); break;
	case 1: UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 按住 W 最高车速 %.1f km/h"), Vm); Ck(TEXT("按住 W 车在走"), Vm > 15); Tap(EKeys::Escape); Ck(TEXT("Esc 打开并暂停"), Ui && GetWorld()->IsPaused() && S.bMenuOpen); Ck(TEXT("鼠标显示且不再捕获"), PC->ShouldShowMouseCursor() && V->GetMouseCaptureMode() != Cm); P0 = G->Car->GetActorLocation(); Sim0 = G->Now; Wait(1); break;
	case 2: Dn(EKeys::W, true); Ck(TEXT("暂停中车与计时都不动"), G->Car->GetActorLocation().Equals(P0, .01) && G->Now == Sim0); Ck(TEXT("打开前按着的 W 不当成菜单操作"), Ui && Ui->MainSel == 0); Up(EKeys::W); Tap(EKeys::Down, 3); Tap(EKeys::Enter); Ck(TEXT("进入设置"), Ui && Ui->Page == SSAMenu::Set); Rv = S.Rev;
		Tap(EKeys::E, 3); Ck(TEXT("找到 TCS"), Row(TEXT("牵引力"))); S.bTcs = false; Tap(EKeys::Right); Ck(TEXT("TCS 打开且 Rev +1"), S.bTcs && S.Rev == Rv + 1); Tap(EKeys::Right); Ck(TEXT("到头再按不改值也不加 Rev"), S.bTcs && S.Rev == Rv + 1); Ck(TEXT("街机模式一项已去掉"), !Row(TEXT("街机模式"))); Tap(EKeys::E); Ck(TEXT("找到镜头距离"), Row(TEXT("镜头距离"))); Tap(EKeys::Gamepad_DPad_Right); Ck(TEXT("手柄十字键加一格"), FMath::IsNearlyEqual(S.CamDist, 1.05f, .001f) && Ui->bPad); Wait(.3); break;
	case 3: Tap(EKeys::Q, 2); Ck(TEXT("到操作页"), Ui && Ui->Tab == 2 && Row(TEXT("升挡"))); Tap(EKeys::Enter); Tap(EKeys::Up); Ck(TEXT("方向键拒绝绑定"), Ui->Cap >= 0); Tap(EKeys::Q); Ck(TEXT("Q 冲突有提示且未改"), Ui->Cap >= 0 && Ui->CapMsg.Contains(TEXT("降挡")) && S.K(ESAKey::ShiftUp) == EKeys::E); Tap(EKeys::Q); Ck(TEXT("再按 Q 互换"), Ui->Cap < 0 && S.K(ESAKey::ShiftUp) == EKeys::Q && S.K(ESAKey::ShiftDown) == EKeys::E); Wait(.3); break;
	case 4: Tap(EKeys::Gamepad_LeftShoulder, 2); Ck(TEXT("到画面页"), Ui && Ui->Tab == 0 && Row(TEXT("垂直同步"))); Tap(EKeys::Right); Ck(TEXT("垂直同步生效"), CVar(TEXT("r.VSync")) == 1); Row(TEXT("帧率上限")); Tap(EKeys::Right, 2); Ck(TEXT("限 60 帧生效"), CVar(TEXT("t.MaxFPS")) == 60); Row(TEXT("阴影")); Tap(EKeys::Left); Ck(TEXT("阴影降一档生效"), U->GetShadowQuality() == 2 && CVar(TEXT("sg.ShadowQuality")) == 2); Ck(TEXT("总画质显示自定义"), Ui->Rows[Ui->Sel - 1].Val() == TEXT("自定义")); Row(TEXT("渲染分辨率")); for (int32 I = 0; I < 12 && S.RenderScale != 100; ++I) Tap(EKeys::Enter); Ck(TEXT("渲染 100% 生效"), CVar(TEXT("r.ScreenPercentage")) == 100 && CVar(TEXT("r.DynamicRes.OperationMode")) == 0); Wait(.3); break;
	case 5: { FDynamicResolutionStateInfos I; GEngine->GetDynamicResolutionCurrentStateInfos(I); Ck(TEXT("动态分辨率确实停了"), I.Status != EDynamicResolutionStatus::Enabled); FIntPoint R; int32 Md; VideoNow(R, Md); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 切换前 %dx%d 模式%d 可选 %d 种"), R.X, R.Y, Md, Ui->Res().Num()); Res0 = R; Row(TEXT("分辨率")); Tap(R.X > 1280 ? EKeys::Left : EKeys::Right); Row(TEXT("应用")); Tap(EKeys::Enter); Ck(TEXT("弹出 15 秒确认"), Ui->Dlg == SSAMenu::Video && VideoEnd > T + 14); Wait(2); break; }
	case 6: { FIntPoint R; int32 Md; VideoNow(R, Md); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 切换后 %dx%d"), R.X, R.Y); Ck(TEXT("分辨率已变"), R != Res0); Wait(14.5); break; }
	case 7: { FIntPoint R; int32 Md; VideoNow(R, Md); Ck(TEXT("不确认则自动还原且不存档"), R == Res0 && Ui && Ui->Dlg == SSAMenu::None && S.WinMode == -1); Tap(EKeys::Escape); Ck(TEXT("Esc 回主页"), Ui && Ui->Page == SSAMenu::Main); Tap(EKeys::Up, 3); Wait(.3); break; }
	case 8: Dn(EKeys::Enter); Ck(TEXT("继续：取消暂停"), !Ui && !GetWorld()->IsPaused() && !S.bMenuOpen); Ck(TEXT("输入模式与鼠标还原"), V->GetMouseCaptureMode() == Cm && !PC->ShouldShowMouseCursor() && !V->IgnoreInput() && PC->GetHUD() && PC->GetHUD()->bShowHUD); Dn(EKeys::Enter, true); Ck(TEXT("还按着的回车不传给游戏"), !PC->IsInputKeyDown(EKeys::Enter)); Up(EKeys::Enter); Wait(.5); break;
	case 9: Ck(TEXT("恢复后没有残留油门"), G->Car->Chassis->Cmd.KeyThrottle == 0 && G->Car->Chassis->Drv.throttle < .01); Ck(TEXT("计时继续"), G->Now > Sim0); Ck(TEXT("TCS 已传到车上"), G->Car->Sim().tcs); Dn(EKeys::W); Wait(.3); break;
	case 10: Ck(TEXT("恢复后 W 有效"), G->Car->Chassis->Cmd.KeyThrottle == 1); Up(EKeys::W); Tap(EKeys::Gamepad_Special_Right); Ck(TEXT("Start 打开"), !!Ui); Wait(.5); break;
	case 11: Ck(TEXT("鼠标点“重置车辆”"), Mouse(FHit::Row, 1, .5f) && !Ui && !GetWorld()->IsPaused() && !S.bMenuOpen); Wait(.5); break;
	case 12: Ck(TEXT("重置后车静止"), FMath::Abs(G->Car->Kmh()) < 3); Tap(EKeys::Escape); Tap(EKeys::Down, 2); Tap(EKeys::Enter); Ck(TEXT("进车库"), G->Car->bGarage && !Ui && !GetWorld()->IsPaused()); Wait(.5); break;
	case 13: Tap(EKeys::Escape); Ck(TEXT("车库里 Esc 不弹菜单"), !Ui); Wait(.5); break;
	case 14: Ck(TEXT("车库里 Esc 离开车库"), !G->Car->bGarage && !Ui); Tap(EKeys::Escape); Wait(.5); break;
	case 15: { Rv = S.Rev; Tap(EKeys::Down, 3); Tap(EKeys::Enter); Wait(.5); break; }
	case 16: { if (!Ui) { Ck(TEXT("设置页还开着"), false); Done(); return; } const float G0 = S.Fov; Ck(TEXT("鼠标点分页"), Mouse(FHit::Tab, 4, .5f) && Ui->Tab == 4); Wait(.5); (void)G0; break; }
	case 17: if (!Ui) { Ck(TEXT("设置页还开着"), false); Done(); return; } Ck(TEXT("鼠标点滑条"), Mouse(FHit::Bar, 0, 1.f / 3) && FMath::IsNearlyEqual(S.Fov, 70, 1.1f) && Mouse(FHit::Bar, 0, .5f) && S.Fov > 75 && S.Rev > Rv); Ui->Sel = 0; S.Fov = 71; Tap(EKeys::Left); Ck(TEXT("左键减一格"), S.Fov == 70); Tap(EKeys::Escape, 2); Ck(TEXT("连按 Esc 回到游戏"), !Ui && !GetWorld()->IsPaused()); Wait(.5); break;
	case 18: if (Sub == 0) { Pad(1); ++Sub; StepT = T + .4; break; }
		if (Sub == 1) { Ck(TEXT("踩住手柄扳机有油门"), G->Car->Chassis->Cmd.PadThrottle > .9f); Tap(EKeys::Escape); Pad(0); ++Sub; StepT = T + .4; break; }
		if (Sub == 2) { Tap(EKeys::Escape); ++Sub; StepT = T + .4; break; }
		if (Sub == 3) { ++Sub; Ck(TEXT("菜单里松开扳机，恢复后没有残留油门"), G->Car->Chassis->Cmd.PadThrottle == 0 && G->Car->Chassis->Drv.throttle < .01); }
		Tap(EKeys::Escape); Tap(EKeys::Up); Tap(EKeys::Enter); Ck(TEXT("退出要二次确认，默认停在“留在游戏”"), Ui && Ui->Dlg == SSAMenu::Quit && Ui->DlgSel == 1); Tap(EKeys::Enter); Ck(TEXT("留在游戏"), Ui && Ui->Dlg == SSAMenu::None); Tap(EKeys::Enter); Tap(EKeys::Left); UE_LOG(LogTemp, Display, TEXT("SA_MENU_T 结束 失败 %d 项，下一步真正退出"), Bad); Tap(EKeys::Enter); Wait(5); break;
	case 19: Ck(TEXT("退出"), false); Done(); break;
	default: break;
	}
}
