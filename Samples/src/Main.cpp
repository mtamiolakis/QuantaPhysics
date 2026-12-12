#include "Application/Application.h"

#include <raylib.h>

int main()
{
	// The demos load from ./resources.
	ChangeDirectory(QUANTA_SAMPLES_DIR);

	QuantaRenderer::Application app;
	return app.Run();
}