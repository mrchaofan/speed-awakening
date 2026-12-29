#include "Modules/ModuleManager.h"
#include "SAMenu.h"
#include "Framework/Application/SlateApplication.h"
#include "SAShell.h"
#include "Misc/CommandLine.h"
#include "Misc/CoreDelegates.h"

/** 模块在引擎读地图、建世界之前载入：Shipping 包在这里把测试参数一次清掉，后面几十处 FParse 自然读不到 */
class FSAModule : public FDefaultGameModuleImpl
{
	virtual void StartupModule() override
	{
#if UE_BUILD_SHIPPING
		const bool bClean = true;
#else
		const bool bClean = FParse::Param(FCommandLine::Get(), TEXT("SAShipArgs"));
#endif
		if (bClean) { const FString A = FCommandLine::Get(), B = sashell::CleanArgs(A); if (A != B) FCommandLine::Set(*B); UE_LOG(LogTemp, Display, TEXT("SA_SHELL 清参数后：%s"), FCommandLine::Get()); }
		if (FSlateApplication::IsInitialized()) USAMenu::Screen(true);   // 游戏窗口还没开：趁独占全屏没改显示模式，记下屏幕真实尺寸
		FCoreDelegates::GetOnPostEngineInit().AddStatic(&sashell::Boot);
	}
};
IMPLEMENT_PRIMARY_GAME_MODULE(FSAModule, SpeedAwakening, "SpeedAwakening");
