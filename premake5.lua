workspace "Quanta"
	configurations
	{
		"Debug",
		"Release",
		"Profile"
	}

	-- x64: Windows desktop. ARM64: Windows on ARM, to compile and test the NEON backend.
	-- Quest/Android needs the NDK and is built outside premake.
	platforms
	{
		"x64",
		"ARM64"
	}

	filter "platforms:x64"
		architecture "x64"
	filter "platforms:ARM64"
		architecture "ARM64"
	filter {}

	startproject "QuantaRenderer"

	newoption {
		trigger = "simd",
		value = "LEVEL",
		description = "SIMD instruction set for Quanta on x64 (ARM64 always uses NEON)",
		allowed = {
			{ "scalar", "No SIMD: plain C++ reference backend" },
			{ "sse4",   "SSE4.1 (any x64 from the last 15 years)" },
			{ "avx2",   "AVX2 + FMA" },
			{ "avx512", "AVX-512" },
		},
		default = "avx2"
	}


outputdir = "%{cfg.buildcfg}-%{cfg.system}-%{cfg.architecture}"

RAYLIB = "QuantaRenderer/vendor/raylib/src"

project "Raylib"
    kind "StaticLib"
    language "C"
    cdialect "C99"
    staticruntime "Off"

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

	filter "configurations:Profile"
		runtime "Release"
		optimize "On"
		symbols "Off"

project "Quanta"
	location "Quanta"
	kind "SharedLib"
	language "C++"
	cppdialect "C++17"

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

	-- SIMD level (x64 only). SimdConfig.h detects the level from the compiler's macros (__AVX2__, __AVX512F__,
	-- __aarch64__ / _M_ARM64), except scalar, which has to be forced.
	filter "options:simd=scalar"
		defines { "QT_SIMD_FORCE_SCALAR" }
	filter { "platforms:x64", "options:simd=avx2" }
		vectorextensions "AVX2"
	filter { "platforms:x64", "options:simd=avx512", "toolset:msc*" }
		buildoptions { "/arch:AVX512" }
	filter { "platforms:x64", "options:simd=avx512", "toolset:not msc*" }
		buildoptions { "-mavx512f", "-mavx512vl", "-mavx512bw", "-mavx512dq", "-mfma" }
	filter {}

	filter "system:windows"
		staticruntime "Off"
		systemversion "latest"

		defines
		{
			"QT_PLATFORM_WINDOWS",
			"QT_BUILD_DLL"
		}

		postbuildcommands
		{
			("{COPY} %{cfg.buildtarget.relpath} ../bin/" .. outputdir .. "/QuantaRenderer")
		}

	-- Shared library on Linux/Android: export only what QUANTA_API marks.
	filter "system:not windows"
		pic "On"
		visibility "Hidden"
		defines { "QT_BUILD_DLL" }

	filter "configurations:Debug"
		defines
		{
			"QT_DEBUG",
			"QT_ENABLE_DIAGNOSTICS"
		}
		symbols "On"

	filter "configurations:Release"
		defines
		{
			"QT_RELEASE"
		}
		runtime "Release"
		optimize "Speed"
		intrinsics "On"
		linktimeoptimization "On"

	filter "configurations:Profile"
		defines
		{
			"QT_PROFILE"
		}
		runtime "Release"
		optimize "Speed"
		intrinsics "On"
		linktimeoptimization "On"

	filter { "configurations:Release or Profile", "toolset:msc*" }
		buildoptions { "/Ob3", "/GS-" }
	filter {}

project "QuantaRenderer"
	location "QuantaRenderer"
	kind "ConsoleApp"
	language "C++"
	cppdialect "C++17"

	targetdir ("bin/" .. outputdir .. "/%{prj.name}")
	objdir ("obj/" .. outputdir .. "/%{prj.name}")

	files
	{
		"%{prj.name}/src/**.h",
		"%{prj.name}/src/**.cpp",

		"%{prj.name}/vendor/imgui/imgui.cpp",
		"%{prj.name}/vendor/imgui/imgui_draw.cpp",
		"%{prj.name}/vendor/imgui/imgui_tables.cpp",
		"%{prj.name}/vendor/imgui/imgui_widgets.cpp",
		"%{prj.name}/vendor/imgui/imgui_demo.cpp",
		"%{prj.name}/vendor/rlImGui/rlImGui.cpp"
	}

	includedirs
	{
		"%{prj.name}/src",
		"Quanta/src",
		RAYLIB,
		"%{prj.name}/vendor/raygui/src",
		"%{prj.name}/vendor/imgui",
		"%{prj.name}/vendor/rlImGui"
	}

	links
	{
		"Quanta",
		"Raylib"
	}

	implicitlink "Off"

	filter "system:windows"
		staticruntime "Off"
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
			"QT_DEBUG",
			"QT_ENABLE_DIAGNOSTICS"
		}
		symbols "On"

	filter "configurations:Release"
		defines
		{
			"QT_RELEASE"
		}
		runtime "Release"
		optimize "Speed"
		symbols "Off"

	filter "configurations:Profile"
		defines
		{
			"QT_PROFILE"	-- the Profiler panel, reading the engine's profiler
		}

		runtime "Release"
		optimize "Speed"