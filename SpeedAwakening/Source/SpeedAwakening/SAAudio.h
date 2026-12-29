#pragma once
#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "GameFramework/Actor.h"
#include "SAAudio.generated.h"

/** 片头状态 ASAGameMode::bAttract 合并后改为 1 */
#ifndef SA_HAS_ATTRACT
#define SA_HAS_ATTRACT 1
#endif

class ASACar; class ASACity;

/** 全部车声与环境声的唯一声源：立体声、不做引擎空间化，混音与合成在音频线程（SAAudioMix）。 */
UCLASS()
class USAMixSynth : public USynthComponent
{
	GENERATED_BODY()
public:
	USAMixSynth(const FObjectInitializer& O) : Super(O) { NumChannels = 2; bIsUISound = bAlwaysPlay = true; bAllowSpatialization = false; PreferredBufferLength = 512; }   // 界面声：暂停时继续运行，由混音自行淡出
	TSharedPtr<struct FSAMixShared, ESPMode::ThreadSafe> Sh;
protected:
	virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& P) override;
};

/** 每帧把车辆、车流、轻轨与听者的状态交给混音器。只读，不改动力学。
 *  -SARec=前缀 [-SARecSec=秒] 把混音录成 wav，并导出引擎输入序列供离线对照；-SAMute 合成照常进行但不送往扬声器。 */
UCLASS()
class ASAAudio : public AActor
{
	GENERATED_BODY()
public:
	ASAAudio(); virtual void BeginPlay() override; virtual void Tick(float Dt) override; virtual void EndPlay(const EEndPlayReason::Type R) override;
private:
	UFUNCTION() void OnHit(UPrimitiveComponent* A, AActor* O, UPrimitiveComponent* C, FVector N, const FHitResult& H);
	void Report(bool bEnd); void SaveRec(); void Probe(const FVector& P);
	UPROPERTY() TObjectPtr<USAMixSynth> Synth; UPROPERTY() TObjectPtr<class UPointLightComponent> Flash; TWeakObjectPtr<ASACar> Car; TWeakObjectPtr<ASACity> City; TSharedPtr<struct FSAMixShared, ESPMode::ThreadSafe> Sh;
	FString CarId, Rec; double TickS = 0; int64 TickN = 0; double Now = 0, HitT = -1, RepT = 0, FlashT = -1; float HitE = 0, Scrape = 0, Enc = 0, Wall[2] = { 30, 30 }, Up[3] = { 1, 1, 1 }; int32 ProbeAt = 0, Clicks = 0, Pops = 0; float ClickT = 0; bool bShift = false, bHand = true, bFirst = true; FVector LastEar = FVector::ZeroVector;
	struct FNpc { float V = 0, Rpm = 900, Load = .2f; double Seen = 0; }; TMap<int32, FNpc> Npc;
};
