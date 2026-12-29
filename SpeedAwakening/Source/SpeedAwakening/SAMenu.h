#pragma once
#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAMenu.generated.h"

class SSAMenu;

/** 暂停菜单。自成一体：随游戏世界创建，用 Slate 输入预处理器监听 Esc 与手柄 Start，不需要别处调用。自动测试里不创建。
 *  调试：-SAMenuShot=页名[,页名] 截图到 Saved/Shots/menu_页名.png 后退出；-SAMenuTest=walk|keep|clean 模拟按键走查。 */
UCLASS()
class USAMenu : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override;
	virtual void Tick(float Dt) override; virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAMenu, STATGROUP_Tickables); }

	bool RealMouseOff() const { return !TestName.IsEmpty() && !bSynth; }   // 走查时只认走查自己发的鼠标
	void Open(); void Close(); bool IsOpen() const { return Ui.IsValid(); } FString Why;   // 自动暂停的原因，显示在标题下，关闭菜单时清空
	/** 按键入口：返回 true 表示被菜单吃掉，不再传给游戏 */
	bool OnKey(const FKey& K, bool bRepeat); bool OnKeyUp(const FKey& K) { return Held.Remove(K) > 0; }

	class ASAGameMode* Game() const; static int32 RowOf(const FString& Name);   // 主菜单里某项是第几行，走查用
	 APlayerController* Player() const; UPROPERTY() TObjectPtr<class UFont> Font;
	// 画面：引擎负责的部分走 UGameUserSettings；工程配置优先级更高的几项在这里强制生效
	void ApplyImage(); static void VideoNow(FIntPoint& Res, int32& Mode); void TryVideo(FIntPoint Res, int32 Mode); void EndVideo(bool bKeep); double VideoEnd = 0; int32 DynMin = 0, DynMax = 0, Min0 = 58, Max0 = 80; FIntPoint LastPx = FIntPoint::ZeroValue; static FIntPoint FitWindow(FIntPoint R); static const struct FDisplayMetrics& Screen(bool bBoot = false); static FIntPoint Desk();
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
private:
	void SetVideo(FIntPoint Res, int32 Mode); void Shots(); void Test();
	TSharedPtr<SSAMenu> Ui; TSharedPtr<class IInputProcessor> In; TSet<FKey> Held; bool bOldCursor = false, bOldHud = true, bBoot = false; int32 Mode0 = 2, Dyn0 = 0, Step = 0, Bad = 0; float Sp0 = 0; FIntPoint Res0 = FIntPoint::ZeroValue; double StepT = 0; TArray<FString> Pages; FString TestName; bool bSynth = false;
};
