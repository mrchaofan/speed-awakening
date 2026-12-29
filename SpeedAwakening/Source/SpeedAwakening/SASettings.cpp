#include "SASettings.h"
#include "HAL/FileManager.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"

FSASettings& FSASettings::Get() { static FSASettings S; static bool b = false; if (!b) { b = true; S.Load(); } return S; }

/** 自动测试运行：不读写玩家存档、不出菜单，保证结果可重复。-SAMenuShot / -SAMenuTest / -SAViewTest 要用到菜单与存档，例外。 */
bool FSASettings::Auto()
{
	const TCHAR* C = FCommandLine::Get(); if (FCString::Stristr(C, TEXT("-SAMenuShot=")) || FCString::Stristr(C, TEXT("-SAMenuTest=")) || FCString::Stristr(C, TEXT("-SAViewTest"))) return false; if (!FApp::CanEverRender()) return true;
	for (const TCHAR* K : { TEXT("-SAAuto"), TEXT("-SATest"), TEXT("-SAGuard"), TEXT("-SACams"), TEXT("-SACarShots"), TEXT("-SAShots"), TEXT("-SASect") }) if (FCString::Stristr(C, K)) return true;
	return FApp::IsUnattended();
}

/** 有固定用途、不能改作他用的键：方向键只管视角与菜单导航，G 车库，Esc 菜单 */
bool FSASettings::Fixed(const FKey& K) { for (const FKey& X : { EKeys::Escape, EKeys::G, EKeys::Up, EKeys::Down, EKeys::Left, EKeys::Right, EKeys::Tilde, EKeys::LeftCommand, EKeys::RightCommand }) if (K == X) return true; return !K.IsValid() || K.IsGamepadKey() || K.IsMouseButton() || K.IsAnalog() || K.IsTouch(); }

namespace
{
	const TCHAR* Head = TEXT("SA_SETTINGS 3");
	const TCHAR* KeyId[int32(ESAKey::Num)] = { TEXT("Left"), TEXT("Right"), TEXT("Throttle"), TEXT("Brake"), TEXT("Hand"), TEXT("ShiftUp"), TEXT("ShiftDown"), TEXT("Camera"), TEXT("LookBack"), TEXT("Reset"), TEXT("Night"), TEXT("Mode"), TEXT("Tcs"), TEXT("Abs"), TEXT("Gearbox"), TEXT("Swap"), TEXT("Map"), TEXT("Race") };
	/** 存档：每行“名字=值”。-SASet=路径 可另指文件，测试用它避开玩家存档。 */
	FString File() { FString P; return FParse::Value(FCommandLine::Get(), TEXT("SASet="), P) ? P : FParse::Param(FCommandLine::Get(), TEXT("SAViewTest")) ? FPaths::ProjectSavedDir() / TEXT("viewtest.ini") : FPaths::ProjectSavedDir() / TEXT("settings.ini"); }
	template <class F, class B, class I> void Each(FSASettings& S, F&& Num, B&& Flag, I&& Int)
	{
		Num(TEXT("SteerSpeed"), S.SteerSpeed, .5f, 2.f); Num(TEXT("PadDead"), S.PadDead, 0.f, .4f); Num(TEXT("PadCurve"), S.PadCurve, 1.f, 3.f); Num(TEXT("Fov"), S.Fov, 55.f, 100.f); Num(TEXT("CamDist"), S.CamDist, .7f, 1.6f); Num(TEXT("VolMaster"), S.VolMaster, 0.f, 1.f); Num(TEXT("VolEngine"), S.VolEngine, 0.f, 1.f); Num(TEXT("VolSfx"), S.VolSfx, 0.f, 1.f); Num(TEXT("VolMusic"), S.VolMusic, 0.f, 1.f); Num(TEXT("Gamma"), S.Gamma, 1.6f, 2.8f); Num(TEXT("RenderScale"), S.RenderScale, 0.f, 100.f); Num(TEXT("ViewSens"), S.ViewSens, .3f, 3.f); Num(TEXT("UiScale"), S.UiScale, .8f, 1.4f); Num(TEXT("Rumble"), S.Rumble, 0.f, 1.f);
		Flag(TEXT("TCS"), S.bTcs); Flag(TEXT("ABS"), S.bAbs); Flag(TEXT("Tyre"), S.bTyre); Flag(TEXT("Auto"), S.bAuto); Flag(TEXT("Hud"), S.bHud); Flag(TEXT("MiniMap"), S.bMini); Flag(TEXT("Ghost"), S.bGhost); Flag(TEXT("RaceCars"), S.bRaceCars); Flag(TEXT("ViewInvY"), S.bViewInvY); Flag(TEXT("MouseView"), S.bMouseView); Flag(TEXT("Contrast"), S.bContrast); Flag(TEXT("Blur"), S.bBlur); Flag(TEXT("SpeedCam"), S.bSpeedCam); Flag(TEXT("FocusPause"), S.bFocusPause); Int(TEXT("Assist"), S.Assist, 0, 2); Flag(TEXT("Street"), S.bStreet); Flag(TEXT("Police"), S.bPolice); Int(TEXT("Weather"), S.Weather, 0, 3); Int(TEXT("Foe"), S.Foe, 0, 2); Int(TEXT("ResX"), S.ResX, 0, 16384); Int(TEXT("ResY"), S.ResY, 0, 16384); Int(TEXT("WinMode"), S.WinMode, -1, 2);
	}
}

/** 逐项校验：缺项、越界、非数字都用默认值；文件头不对视为损坏，另存为 .bad 后整体回到默认。 */
void FSASettings::Load()
{
	if (Auto()) return; const FString P = File(); TArray<FString> L; if (!IFileManager::Get().FileExists(*P)) { bFresh = true; return; }
	if (IFileManager::Get().FileSize(*P) > 65536 || !FFileHelper::LoadFileToStringArray(L, *P) || !L.Num() || (L[0].TrimStartAndEnd() != Head && L[0].TrimStartAndEnd() != TEXT("SA_SETTINGS 2") && L[0].TrimStartAndEnd() != TEXT("SA_SETTINGS 1"))) { UE_LOG(LogTemp, Warning, TEXT("SA_SET 设置文件损坏，已恢复默认，原文件另存为 .bad")); IFileManager::Get().Move(*(P + TEXT(".bad")), *P); return; }
	TMap<FString, FString> M; for (const FString& X : L) { FString A, B; if (X.Split(TEXT("="), &A, &B)) M.Add(A.TrimStartAndEnd(), B.TrimStartAndEnd()); }
	bOldPx = L[0].TrimStartAndEnd() != Head; if (L[0].TrimStartAndEnd() == TEXT("SA_SETTINGS 1")) for (const TCHAR* K : { TEXT("TCS"), TEXT("ABS"), TEXT("Assist") }) M.Remove(K);   // 第 1 版存档：电子系统的默认值改过，按新默认来一次，之后以玩家设置为准
	if (const FString* O = M.Find(TEXT("Volume")); O && !M.Contains(TEXT("VolMaster"))) { const FString Old = *O; M.Add(TEXT("VolMaster"), Old); }   // 旧存档只有一个音量
	Each(*this, [&](const TCHAR* K, float& V, float Lo, float Hi) { if (const FString* X = M.Find(K); X && X->IsNumeric()) { const float F = FCString::Atof(**X); if (FMath::IsFinite(F) && F >= Lo && F <= Hi) V = F; } },
		[&](const TCHAR* K, bool& V) { if (const FString* X = M.Find(K)) { if (*X == TEXT("1")) V = true; else if (*X == TEXT("0")) V = false; } },
		[&](const TCHAR* K, int32& V, int32 Lo, int32 Hi) { if (const FString* X = M.Find(K); X && X->IsNumeric()) { const int32 I = FCString::Atoi(**X); if (I >= Lo && I <= Hi) V = I; } });
	if (RenderScale > 0 && RenderScale < 40) RenderScale = 0;
	const FSASettings D; TSet<FKey> Used; bool bBad = false;
	for (int32 I = 0; I < int32(ESAKey::Num); ++I) { if (const FString* X = M.Find(FString(TEXT("Key")) + KeyId[I])) if (const FKey K(**X); !Fixed(K)) Key[I] = K; bool b = false; Used.Add(Key[I], &b); bBad |= b; }
	if (bBad)   // 旧存档没有后来新增的键：默认键已被占用就另挑一个，不动玩家改过的键
	{
		auto Has = [&](int32 I) { return M.Contains(FString(TEXT("Key")) + KeyId[I]); }; TSet<FKey> U; bBad = false; for (int32 J = 0; J < int32(ESAKey::Num); ++J) if (Has(J)) { bool b = false; U.Add(Key[J], &b); bBad |= b; }
		for (int32 I = 0; I < int32(ESAKey::Num); ++I) if (!Has(I)) { if (U.Contains(Key[I])) for (const FKey& K : { EKeys::F, EKeys::H, EKeys::J, EKeys::K, EKeys::L, EKeys::U, EKeys::O, EKeys::P }) if (!U.Contains(K)) { Key[I] = K; break; } bool b = false; U.Add(Key[I], &b); bBad |= b; }
	}
	if (bBad) { UE_LOG(LogTemp, Warning, TEXT("SA_SET 按键有重复，已恢复默认按键")); for (int32 I = 0; I < int32(ESAKey::Num); ++I) Key[I] = D.Key[I]; }
}

/** 先写临时文件再替换，写到一半断电也不会留下半个文件 */
void FSASettings::Save()
{
	if (Auto()) return; FString T = FString(Head) + TEXT("\n");
	Each(*this, [&](const TCHAR* K, float& V, float, float) { T += FString::Printf(TEXT("%s=%.3f\n"), K, V); }, [&](const TCHAR* K, bool& V) { T += FString::Printf(TEXT("%s=%d\n"), K, V); }, [&](const TCHAR* K, int32& V, int32, int32) { T += FString::Printf(TEXT("%s=%d\n"), K, V); });
	for (int32 I = 0; I < int32(ESAKey::Num); ++I) T += FString::Printf(TEXT("Key%s=%s\n"), KeyId[I], *Key[I].ToString());
	const FString P = File(), Q = P + TEXT(".tmp"); if (!FFileHelper::SaveStringToFile(T, *Q, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM) || !IFileManager::Get().Move(*P, *Q, true, true)) UE_LOG(LogTemp, Error, TEXT("SA_SET 设置写入失败 %s"), *P);
}
