workspace "Quanta"
	architecture "x64"

	configurations
	{
		"Debug",
		"Release",
		"Distrib"
	}

	startproject "Sandbox"

outputdir = "%{cfg.buildcfg}-%{cfg.system}-%{cfg.arhcitecture}"

project "Quanta"
	location "Quanta"
	kind "SharedLib"
	language "C++"

	targetdir ("bin/" .. outputdir .. "/%{prj.name}")
	objdir ("obj/" .. outputdir .. "/%{prj.name}")
	
	files
	{
		"%{prj.name}/src/**.h",
		"%{prj.name}/src/**.cpp"
	}

	includedirs
	{
		"%{prj.name}/src",
		"%{prj.name}/vendor/glm"
	}

	filter "system:windows"
		cppdialect "C++17"
		staticruntime "On"
		systemversion "latest"

		defines
		{
			"QT_PLATFORM_WINDOWS",
			"QT_BUILD_DLL"
		}

		postbuildcommands
		{
			("{COPY} %{cfg.buildtarget.relpath} ../bin/" .. outputdir .. "/Sandbox")
		}

	filter "configurations:Debug"
		defines
		{
			"QT_DEBUG"
		}
		symbols "On"

	filter "configurations:Release"
		defines
		{
			"QT_RELEASE"
		}
		optimize "On"

	filter "configurations:Distrib"
		defines
		{
			"QT_DISTRIB"
		}
		optimize "On"

project "Sandbox"
	location "Sandbox"
	kind "ConsoleApp"
	language "C++"

	targetdir ("bin/" .. outputdir .. "/%{prj.name}")
	objdir ("obj/" .. outputdir .. "/%{prj.name}")
	
	pchheader "qtpch.h"
	pchsource "Quanta/src/qtpch.cpp"

	files
	{
		"%{prj.name}/src/**.h",
		"%{prj.name}/src/**.cpp"
	}

	includedirs
	{
		"Quanta/vendor/glm",
		"Quanta/src"
	}

	links
	{
		"Quanta"
	}

	filter "system:windows"
		cppdialect "C++17"
		staticruntime "On"
		systemversion "latest"

		defines
		{
			"QT_PLATFORM_WINDOWS"
		}

	filter "configurations:Debug"
		defines
		{
			"QT_DEBUG"
		}
		symbols "On"

	filter "configurations:Release"
		defines
		{
			"QT_RELEASE"
		}
		optimize "On"

	filter "configurations:Distrib"
		defines
		{
			"QT_DISTRIB"
		}
		optimize "On"