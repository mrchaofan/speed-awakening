#pragma once
#include "CoreMinimal.h"
#include "Components/PrimitiveComponent.h"
#include "Subsystems/WorldSubsystem.h"
#include "SARumble.generated.h"

/** 手柄震动：路面、碰撞、抱死与打滑，全部由车辆物理量算出，只是反馈，不碰任何输入。
 *  低频大马达 = 碰撞与抱死，高频小马达 = 路面与打滑。没用手柄、菜单打开、在车库或暂停时为零。-SARumbleTest 自查 */
UCLASS()
class USARumble : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual void Tick(float Dt) override; virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USARumble, STATGROUP_Tickables); }
	float Road = 0, Lock = 0, Slide = 0, Hit = 0, Low = 0, High = 0;   // 各成分与两个马达的输出，0~1
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
private:
	/** 碰撞冲量除以车重 = 这一下的速度变化，轻撞也认得出；贴地与持续擦蹭每次都很小，不会一直震 */
	UFUNCTION() void OnHit(UPrimitiveComponent* C, AActor* O, UPrimitiveComponent* Oc, FVector Imp, const FHitResult& H); TWeakObjectPtr<UPrimitiveComponent> Bound; float Bump = 0;
	void Send(class APlayerController* PC); void Test(float Dt, class ASAGameMode* G); FVector V0 = FVector::ZeroVector; uint64 HLow = 0, HHigh = 0; float Clock = 0; bool bOn = false;
};
