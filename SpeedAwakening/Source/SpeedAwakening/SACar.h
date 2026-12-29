#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "SAChassis.h"
#include "SALook.h"
#include "SACar.generated.h"

enum class ESAKey : uint8;
class USACarBody; class UPointLightComponent; class UCameraComponent; class UInputAction; class UInputMappingContext;

/** 一辆车可随换乘搬走的全部状态：车型、配置、损伤、停下时的转向与悬挂姿态 */
struct FSACarState { float Hp = 1; FString Id; TArray<int32> Kit; TArray<FSADent> Dents; TMap<FString, float> Energy; TSet<FString> Lost; TArray<FString> Loose; float Absorbed = 0, Steer = 0, Comp[4] = {}, Spin[4] = {}; };

/** 玩家车：根组件是零件凸包底盘，动力学在 SAVehicleModel，输入整形在 SADriverInput，外观在 USACarBody。 */
UCLASS()
class ASACar : public APawn
{
	GENERATED_BODY()
public:
	ASACar();
	virtual void BeginPlay() override; virtual void EndPlay(const EEndPlayReason::Type Why) override; virtual void Tick(float Dt) override; virtual void AsyncPhysicsTickActor(float Dt, float T) override; virtual void SetupPlayerInputComponent(UInputComponent* IC) override; virtual void PawnClientRestart() override;
	/** 相机在所有物体移动之后才定位（CalcCamera 由相机管理器在帧末调用） */
	virtual void CalcCamera(float Dt, struct FMinimalViewInfo& Out) override;

	/** 虚拟按键：测试驾驶员只能写这里，与真实键盘走同一条输入通道。 */
	bool bAutoKeys = false; float KeySteer = 0, KeyThrottle = 0, KeyBrake = 0; bool bKeyHand = false;
	UPROPERTY() TObjectPtr<USAChassis> Chassis;
	const sa::Vehicle& Sim() const { return Chassis->Sim; } sa::Vehicle& Sim() { return Chassis->Sim; }
	float Kmh() const { return float(Chassis->Sim.vx * 3.6); } int32 WheelsOnGround() const { return Chassis->Sim.contacts(); }
	float Warm = 0; UPROPERTY() TArray<TObjectPtr<class UInstancedStaticMeshComponent>> WarmC;
	/** 就地换姿态：速度、轮速、方向盘、踏板清零，手刹拉住直到玩家踩油门或刹车；相机直接就位 */
	void ResetTo(const FTransform& T); void NextCamera(); bool bParked = false;
	/** 自动驻车：松着踏板停稳后自动拉住手刹（斜坡不溜车），踩油门或再踩刹车松开 */
	bool bAutoHold = false;
	/** 换乘：交出当前车的状态；接手另一辆车，停在 T、拉手刹。bHold 期间不收驾驶输入，直到所有踏板与转向都松开过 */
	FSACarState State() const; void Adopt(const FSACarState& S, const FTransform& T); bool bHold = false, bSwapping = false;
	/** 把车贴地放在 P 附近（P.Z 只用来选层）：四轮落在真实地面，悬挂正好处于静载。四轮都有地面才返回 true */
	bool Settle(const FVector& P, float Yaw, FTransform& Out) const { return SettleOf(GetWorld(), Chassis->Sim, P, Yaw, Out, this); } static bool SettleOf(const UWorld* W, const sa::Vehicle& M, const FVector& P, float Yaw, FTransform& Out, const AActor* Skip);
	/** 固定住刚体并隐藏，等场景碰撞就绪 */
	void Freeze(bool b); bool bFrozen = false;
	/** 从 A 到 B、半径 R 的球能走多远（0~1）：静态世界、车流与街具刚体、残骸、城市实例。Inside 为定点检查 */
	float Free(const FVector& A, const FVector& B, float R) const; bool Inside(const FVector& P, float R) const; bool InOwn(const FVector& P, float R) const;
	/** 相机自查（-SACamTest）：每帧定位后用引擎重叠查询复核 */
	bool bCamCheck = false; int32 CamFrames = 0, CamBad = 0; float CamMin = 1e9f; FString CamWhy; int32 CamMode = 0; bool bLookBack = false, bFreeCam = false; FVector CamAtP = FVector::ZeroVector; void CycleMode(); FString ModeName() const;
	/** 视角偏移（方向键、鼠标、触控板、右摇杆）。bViewLock 为真时视角与驾驶输入、所有动作键都不生效，偏移清零（片头用） */
	FSALook Look; int32 LookSkip = 0; bool bViewLock = false; static constexpr float HoodYaw = 75.f, SeatYaw = 115.f; static const FVector* EyeOf(const FString& Id);
	int32 WallHits = 0, CarHits = 0; bool bWreck = false;   // bWreck：血量清零、等着重生，输入全部无效
	TFunction<void()> OnResetPressed, OnNightPressed; float ShotYaw = 0; void SetLamps(bool bOn, float K = 1);
	/** 对手车与警车：同一个类，不接玩家输入、设置和存档，由 FSADriver 按虚拟按键。生成前用 SpawnActorDeferred 填好车型 */
	bool bNpc = false; FString NpcId; TArray<int32> NpcKit; static ASACar* SpawnNpc(UWorld* W, const FString& Id, const TArray<int32>& Kit, const FTransform& T);
	/** 换车（车型 id）；配置自动从存档取 */
	void SetModel(int32 I, bool bSettle = true); void SaveKit(); int32 GetModel() const; void Refit();
	UPROPERTY() TObjectPtr<USACarBody> Vis; TMap<FString, TArray<int32>> Kits;
	/** 为真时忽略驾驶与视角输入（片头与转场） */
	bool bGarage = false, bGarHud = true; float GarYaw = 35.f, GarDist = 560.f, GarPitch = -9.f; void SetGarage(bool bOn);
private:
	UFUNCTION() void OnHit(UPrimitiveComponent* A, AActor* O, UPrimitiveComponent* C, FVector N, const FHitResult& H); void PartHurt(const FString& Part, float E, const FVector& P, const FVector& N);
	UPROPERTY() TObjectPtr<UCameraComponent> Cam; UPROPERTY() TArray<TObjectPtr<class USpotLightComponent>> Lamps;
	UPROPERTY() TObjectPtr<UInputMappingContext> Map; UPROPERTY() TMap<FName, TObjectPtr<UInputAction>> Act; UPROPERTY() TArray<TObjectPtr<UPointLightComponent>> Tails; UPROPERTY() TArray<TObjectPtr<USpotLightComponent>> Studio;
	void PlaceCam(float Dt); void GatherNear(); void CheckCam(); UPROPERTY() TArray<TObjectPtr<UPrimitiveComponent>> NearB; TWeakObjectPtr<class ASACity> City; uint64 CamFrame = 0; bool bCamCut = true; float CamLen = 0, CamHold = 0, Lift = 0, LiftHold = 0, LookW = 0, HoodZ = 112; FString HoodOf; FVector Head = FVector::ZeroVector;
	void Apply(); void Remap(); bool Dn(ESAKey K, const FKey& Alt = FKey()) const; void UpdateLook(float Dt); uint32 SeenRev = 0; bool bCmdMode = false;
	bool bLampOn = false; void PoseBody(float Dt); float PadSteer = 0, PadThrottle = 0, PadBrake = 0; int32 DentSig = 0; double LastHit = -10; FRotator CamRot = FRotator::ZeroRotator, CamBase = FRotator::ZeroRotator; TSet<FString> Wear;
};
