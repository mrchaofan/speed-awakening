#include "SAMusic.h"
#include "ActiveSound.h"
#include "AudioDevice.h"
#include "AudioMixerBlueprintLibrary.h"
#include "Components/AudioComponent.h"
#include "Engine/World.h"
#include "HAL/PlatformMemory.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "SAGameMode.h"
#include "SASettings.h"
#include "Sound/SoundWave.h"
#include "TimerManager.h"
#include "UObject/UObjectGlobals.h"

namespace samusic
{
	// 片头与音量成员由别的模块提供。编译期探测：有就读，没有就用默认值，合并前后都不用改这里
	template<class M> constexpr bool HasAttract = requires(const M& X) { X.bAttract; }; template<class M> bool Attract(const M& X) { if constexpr (HasAttract<M>) return X.bAttract; else return false; }
	template<class S> constexpr bool HasVol = requires(const S& X) { X.VolMusic * X.VolMaster; }; template<class S> float Volume(const S& X) { if constexpr (HasVol<S>) return X.VolMusic * X.VolMaster; else return 1; }
	const TCHAR* Name[] = { TEXT("M_Title"), TEXT("M_TitleSlow"), TEXT("M_TitleDrive") }; const float Bpm[] = { 104, 90, 116 }; constexpr float InT = 1.8f, OutMin = 1.7f, Low = 220, High = 19500;   // 不能到 20000：到顶时引擎会旁路滤波器，再启用用的是旧状态，会有小跳变
	float Gain(float U) { return U * U * (3 - 2 * U); } float Cut(float U) { return Low * FMath::Pow(High / Low, U); }   // 扫频按音程均匀
}

bool USAMusic::Want() const { static const bool bDry = FParse::Param(FCommandLine::Get(), TEXT("SAMusicDry")); if (bTest) return tWant && !bDry; const ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); return G && samusic::Attract(*G); }
bool USAMusic::Focus() const { return bTest ? tFocus : FApp::HasFocus(); }
float USAMusic::Vol() const { return FMath::Clamp(samusic::Volume(FSASettings::Get()), 0.f, 1.f) * tVol; }

void USAMusic::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); GConfig->GetInt(TEXT("SAMusic"), TEXT("Style"), Style, GGameIni); FParse::Value(FCommandLine::Get(), TEXT("SAMusicStyle="), Style); Style = FMath::Clamp(Style, 0, 2); Beat = 60 / samusic::Bpm[Style];
	bTest = FParse::Param(FCommandLine::Get(), TEXT("SAMusicTest")); V = Vol(); if (bTest) UE_LOG(LogTemp, Display, TEXT("SA_MUSIC 接口 bAttract %s，音量 %s"), samusic::HasAttract<ASAGameMode> ? TEXT("已接") : TEXT("未接"), samusic::HasVol<FSASettings> ? TEXT("已接") : TEXT("未接"));
}
void USAMusic::Deinitialize() { Stop(); Super::Deinitialize(); }

/** 异步载入，不卡片头；载入后若已离开片头就不播 */
void USAMusic::Load()
{
	if (bLoading || bFail) return; bLoading = true; const FString P = FString(TEXT("/Game/Audio/")) + samusic::Name[Style];
	LoadPackageAsync(P, FLoadPackageAsyncDelegate::CreateWeakLambda(this, [this](const FName&, UPackage* K, EAsyncLoadingResult::Type) { bLoading = false; Wave = K ? FindObject<USoundBase>(K, samusic::Name[Style]) : nullptr; if (!Wave) { bFail = true; UE_LOG(LogTemp, Warning, TEXT("SA_MUSIC 找不到配乐资产 %s"), samusic::Name[Style]); } }));
}
void USAMusic::Start()
{
	U = 0; bOut = false; Comp = UGameplayStatics::CreateSound2D(this, Wave, 1, 1, 0, nullptr, false, false); if (!Comp) { bFail = true; return; }   // 没有音频设备（-nosound）
	Comp->bIsUISound = true;   // 菜单暂停世界时继续播，不被引擎硬停
	Comp->VolumeMultiplier = 0; Comp->bEnableLowPassFilter = true; Comp->LowPassFilterFrequency = samusic::Low; Comp->Play(At);   // 起播前必须直接写属性：Set 系列的滤波函数只对已在发声的声音有效
	 PlayT = At; ++Starts;
}
void USAMusic::Stop() { if (Comp) { Comp->Stop(); Comp->DestroyComponent(); } Comp = nullptr; Wave = nullptr; U = 0; bOut = false; }   // 解引用后由垃圾回收释放，驾驶时不占内存

void USAMusic::Tick(float)
{
	const float Dt = FMath::Min(float(FApp::GetDeltaTime()), .1f); if (bTest) Test(Dt); const bool bW = Want(); if (!Comp && !bW) { if (Wave) Wave = nullptr; return; }
	if (!Comp) { if (!Wave) { Load(); return; } Start(); if (!Comp) return; } PlayT += FApp::GetDeltaTime();
	if (!bW && !bOut) { const double E = FMath::CeilToDouble((PlayT + samusic::OutMin) / Beat) * Beat; OutT = float(E - PlayT); } bOut = !bW;   // 淡出收在 1.7 s 之后的第一个拍点
	U = FMath::Clamp(U + (bW ? Dt / samusic::InT : -Dt / OutT), 0.f, 1.f); if (bOut && U <= 0) { Stop(); return; }
	Foc = FMath::FInterpConstantTo(Foc, Focus() ? 1.f : 0.f, Dt, Focus() ? 1.25f : 4.f); V += (Vol() - V) * (1 - FMath::Exp(-Dt / .06f));   // 失焦由引擎静音，回来时在这里缓升；拖动音量滑块取平滑
	Comp->SetVolumeMultiplier(samusic::Gain(U) * samusic::Gain(Foc) * V); Comp->SetLowPassFilterFrequency(Comp->LowPassFilterFrequency = samusic::Cut(U));
}

/** 走查（加 -SAMusicDry 只录不播，作内存对照）：淡入 → 退出 → 重进 → 0.3 s 间隔反复进出 → 暂停 → 失焦 → 调音量 → 退出。录音交给 Scripts/check_audio.py 分析 */
void USAMusic::Test(float Dt)
{
	struct FE { double At; const TCHAR* N; }; static const FE Ev[] = { { 1, TEXT("进入") }, { 9, TEXT("退出") }, { 13, TEXT("进入") }, { 17, TEXT("快速反复") }, { 21, TEXT("暂停") }, { 24, TEXT("继续") }, { 26, TEXT("失焦") }, { 28, TEXT("回焦") }, { 31, TEXT("音量半") }, { 33, TEXT("音量满") }, { 36, TEXT("循环") }, { 50, TEXT("退出") }, { 54, TEXT("结束") } };
	auto Mb = [] { return FPlatformMemory::GetStats().UsedPhysical / 1048576.; };
	if (Step < 0) { Step = 0; At = 60;/* 从全频段的段落起播，便于测扫频 */ UAudioMixerBlueprintLibrary::StartRecordingOutput(this, 60); Mem0 = uint64(Mb()); UE_LOG(LogTemp, Display, TEXT("SA_MUSIC 录音开始")); }
	if (FAudioDevice* D = GetWorld()->GetAudioDeviceRaw(); D && FParse::Param(FCommandLine::Get(), TEXT("DeterministicAudio"))) { /* 该模式没有音频线程，可在游戏线程读 */ int32 N = 0; for (const FActiveSound* S : D->GetActiveSounds()) if (S && S->GetSound() && S->GetSound()->GetName().StartsWith(TEXT("M_Title"))) ++N; Most = FMath::Max(Most, N); }
	if (bLoading) return;   // 固定步长下模拟时间快过磁盘，等载入完再走
	T += Dt; if (Step == 4 && T < 20.5) { tWant = int32((T - 17) / .3) % 2 == 1; } else if (Step == 4) tWant = true;
	if (Step >= int32(UE_ARRAY_COUNT(Ev)) || T < Ev[Step].At) return; const FString N = Ev[Step].N; ++Step;
	UE_LOG(LogTemp, Display, TEXT("SA_MUSIC 事件 %.3f %s U %.2f 播放位置 %.2f 起播次数 %d 内存 %.0f MB（起始 %llu）"), T, *N, U, PlayT, Starts, Mb(), Mem0);
	if (N == TEXT("进入")) tWant = true; else if (N == TEXT("退出")) tWant = false; else if (N == TEXT("暂停")) UGameplayStatics::SetGamePaused(this, true); else if (N == TEXT("继续")) UGameplayStatics::SetGamePaused(this, false); else if (N == TEXT("失焦")) tFocus = false; else if (N == TEXT("回焦")) tFocus = true; else if (N == TEXT("音量半")) tVol = .5f; else if (N == TEXT("音量满")) tVol = 1;
	else if (N == TEXT("循环")) { if (const USoundWave* S = Cast<USoundWave>(Wave.Get())) { At = S->Duration - 6; UE_LOG(LogTemp, Display, TEXT("SA_MUSIC 资产 %.3f s 流式 %d"), S->Duration, S->IsStreaming(nullptr) ? 1 : 0); } if (Comp) { Comp->Stop(); Comp->Play(At); PlayT = At; } }   // 跳到曲尾前 6 s，听过接缝（此处跳转本身允许有断点）
	else if (N == TEXT("结束")) { UAudioMixerBlueprintLibrary::StopRecordingOutput(this, EAudioRecordingExportType::WavFile, TEXT("SAMusicTest"), FString()); UE_LOG(LogTemp, Display, TEXT("SA_MUSIC 完成 同时发声最多 %d 起播 %d 次 停止后组件 %s"), Most, Starts, Comp ? TEXT("仍在") : TEXT("已释放")); FTimerHandle H; GetWorld()->GetTimerManager().SetTimer(H, [] { FPlatformMisc::RequestExit(false); }, 3, false); }
}
