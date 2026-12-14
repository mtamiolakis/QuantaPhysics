#include "Application/Application.h"

#include <raylib.h>

int main()
{
	// The demos load from ./resources.
	// Either the folder next to the .exe or the source folder.
	if (DirectoryExists(TextFormat("%sresources", GetApplicationDirectory())))
		ChangeDirectory(GetApplicationDirectory());
	else
		ChangeDirectory(QUANTA_SAMPLES_DIR);

	QuantaRenderer::Application app;
	return app.Run();
}