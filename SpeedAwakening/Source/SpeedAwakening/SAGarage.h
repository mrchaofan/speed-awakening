#pragma once
#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "SAGarage.generated.h"

class UStaticMeshComponent; class UMaterialInstanceDynamic;

/** 一辆车的外形数据（stage3/scripts/export_cars.py 写入 Content/Data/cars.json）。长度为米；轮位以两轴中点为原点，下标 0 前 1 后。 */
struct FSACarSpec
{
	FString Id, Name, Code, Years, Engine, Drive; float Power = 0, Torque = 0, Mass = 0, L = 0, W = 0, H = 0, Pop = 0, PopX = 0, PopZ = 0; FVector Head, Tail; float Wx[2] = {}, Wy[2] = {}, Wr[2] = {}, Ww[2] = {}; FLinearColor Color; TArray<FString> Parts;
	/** 只装配当次导出的实体和透明件。旧版清单没有此字段，沿用原搜索方式。 */
	TSet<FString> PartMeshes;
	bool bHasPartMeshes = false;
	/** 铰链点以 UE 厘米存储，角度以弧度存储。 */
	struct FHinge { FVector P, Axis; float Deg; }; TMap<FString, FHinge> Hinges;
	/** 活动件的安装关系。网格坐标为闭合姿态，先应用本件的铰链，再沿父件向上传递。 */
	TMap<FString, FString> Parents;
	TMap<FString, FVector> Explosion;
	/** 显示网格的压缩余量，单位米。旧清单按原车库最大降低量留空。 */
	float BumpM[2] = { .04f, .04f };
	static const TArray<FSACarSpec>& All(); static int32 Find(const FString& Id);
};

enum ESASlot : int32 { Slot_Paint, Slot_Wheel, Slot_Spoiler, Slot_Hood, Slot_Lip, Slot_Skirt, Slot_Diff, Slot_Stance, Slot_Num };

/** 零件化车身：按配置把车门、翼子板、保险杠、灯具、轮毂、尾翼等独立零件装到一起；换件时只重装变动的零件。 */
UCLASS()
class USACarBody : public USceneComponent
{
	GENERATED_BODY()
public:
	void SetCar(int32 I, const TArray<int32>& Kit); void SetSlot(int32 Slot, int32 V); int32 NumOpt(int32 Slot) const; FString OptName(int32 Slot, int32 V) const; static const TCHAR* SlotName(int32 S);
	const FSACarSpec& Spec() const { return FSACarSpec::All()[Car]; }
	/** 每帧：四轮的离地偏移/转向/滚动（下标 FL FR RL RR），灯光与动画 */
	void Pose(float Dt, const float* Susp, const float* Steer, const float* Spin); void SetLights(bool bHead, bool bBrake); float Drop() const;
	int32 Car = 0; TArray<int32> Kit; bool bExplode = false, bOpen = false; float PopA = 0, OpenA = 0;
	/** 碰撞：当前装车零件名、松动、脱落（返回网格供残骸使用）、凹陷参数 */
	TSet<FString> Worn() const; void Loosen(const FString& N); bool Detach(const FString& N, TArray<UStaticMeshComponent*>& Out); void SetDents(const TArray<struct FSADent>& D); void Restore(); float SpeedCm = 0;
	/** 换乘：取松动件名单；把脱落、松动原样装到另一具车身；拆空车身；某套配置的车漆颜色 */
	TArray<FString> LooseParts() const; void Wound(const TSet<FString>& Gone, const TArray<FString>& Loosened); void Clear(); static FLinearColor PaintOf(int32 I, const TArray<int32>& K);
	static void Load(FString& Id, TMap<FString, TArray<int32>>& K); static void Save(const FString& Id, const TMap<FString, TArray<int32>>& K);
private:
	struct FJoint { FSACarSpec::FHinge H; bool bPop; };
	struct FPart { FString Name; TArray<FJoint, TInlineAllocator<2>> Motion; TArray<UStaticMeshComponent*> C; FVector Dir; float Off = 0, Delay = 0, Loose = 0; bool bGone = false; };
	TArray<FPart> P; UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Own; UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Wh; UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Cal;
	UPROPERTY() TMap<FName, TObjectPtr<UMaterialInstanceDynamic>> Mid; float Ex = 0, WhOff = 0; bool bHeadOn = false, bBrakeOn = false, bDent = false; float Shake = 0;
	void Apply(bool bAnim); TArray<FString> Wanted() const; UStaticMeshComponent* Make(const FString& Mesh, bool bCarbon); TArray<FString> SpoilerOpts() const; void Params();
};
