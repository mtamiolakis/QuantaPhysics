workspace "Quanta"
	architecture "x64"

	configurations
	{
		"Debug",
		"Release",
		"Distrib"
	}

	startproject "Sandbox"

outputdir = "%{cfg.buildcfg}-%{cfg.system}-%{cfg.architecture}"

RAYLIB = "Sandbox/vendor/raylib/src"

project "Raylib"
    kind "StaticLib"
    language "C"
    cdialect "C99"
    staticruntime "on"

	targetdir ("bin/" .. outputdir .. "/%{prj.name}")
	objdir ("obj/" .. outputdir .. "/%{prj.name}")

    files {
		RAYLIB .. "/rcore.c",
        RAYLIB .. "/rshapes.c",
        RAYLIB .. "/rtextures.c",
        RAYLIB .. "/rtext.c",
        RAYLIB .. "/rmodels.c",
        RAYLIB .. "/raudio.c",
        RAYLIB .. "/rglfw.c"
    }

    includedirs {
        RAYLIB,
        RAYLIB .. "/external/glfw/include",
    }

    defines { "PLATFORM_DESKTOP", "GRAPHICS_API_OPENGL_33" }

    filter "system:windows"
        defines { "_CRT_SECURE_NO_WARNINGS", "_WINSOCK_DEPRECATED_NO_WARNINGS" }

    -- On macOS, GLFW must be compiled as Objective-C
    -- filter { "system:macosx", "files:**/rglfw.c" }
       -- compileas "Objective-C"

    filter "configurations:Debug"
        runtime "Debug"
        symbols "On"

    filter "configurations:Release"
        runtime "Release"
        optimize "On"
		symbols "Off"

	filter "configurations:Distrib"
		runtime "Release"
		optimize "On"
		symbols "Off"

project "Quanta"
	location "Quanta"
	kind "SharedLib"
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
		"%{prj.name}/src",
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

	files
	{
		"%{prj.name}/src/**.h",
		"%{prj.name}/src/**.cpp"
	}

	includedirs
	{
		"Quanta/src",
		RAYLIB,
		"%{prj.name}/vendor/raygui/src"
	}

	links
	{
		"Quanta",
		"Raylib"
	}

	implicitlink "Off"

	filter "system:windows"
		cppdialect "C++17"
		staticruntime "On"
		systemversion "latest"
		links  -- needed by raylib
		{ 
			"winmm",
			"gdi32",
			"opengl32"
		}  

		defines
		{
			"QT_PLATFORM_WINDOWS"
		}

		postbuildcommands
		{
			("{COPYDIR} %{wks.location}/%{prj.name}/resources %{cfg.targetdir}/resources")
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