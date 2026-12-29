using UnrealBuildTool;
public class SpeedAwakeningTarget : TargetRules
{
	public SpeedAwakeningTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.V8;
		IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
		ExtraModuleNames.Add("SpeedAwakening");
		// 断言宏会把源码的绝对路径（含用户名）写进主程序，这里换成相对路径。只影响本工程的模块，引擎仍用预编译库
		bOverrideBuildEnvironment = true;
		if (ProjectFile != null) AdditionalCompilerArguments = "-fmacro-prefix-map=\"" + ProjectFile.Directory.FullName + "/\"=";
	}
}
