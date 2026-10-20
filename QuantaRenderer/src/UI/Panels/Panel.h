#pragma once

namespace QuantaRenderer { struct ApplicationContext; }

namespace QuantaRenderer::UI
{
	// What panels may need from the application each frame.
	// Filled by demos, or scene
	class Panel
	{
	public:
		Panel(const char* name, bool openByDefault)
			: name(name), open(openByDefault)
		{}

		virtual ~Panel() = default;

		// The name is the ImGui window's ID: ImGui remembers where a window with this
		// name was docked. Keep names unique and never change them.
		const char* GetName() const { return name; }

		bool IsOpen() const { return open; }
		void SetOpen(bool value) { open = value; }
		bool* OpenFlag() { return &open; }

		void Draw(QuantaRenderer::ApplicationContext& context);

	protected:
		virtual void DrawContent(QuantaRenderer::ApplicationContext& context) = 0;

	private:
		const char* name;
		bool open;
	};
}