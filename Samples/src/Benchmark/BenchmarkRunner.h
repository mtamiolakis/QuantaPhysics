#pragma once

#include <Quanta.h>

#include <string>
#include <vector>

namespace QuantaRenderer::Demos { class Demo; }

namespace QuantaRenderer
{
	// Runs every demo of the "Benchmark" category, one after the other, for the same simulated time,
	// times each fixed step and writes the statistics to a CSV file, for comparing changes.
	//
	// Every scene runs the same number of steps, one per frame, whatever the frame rate: the work is the same
	// on every run, so results are comparable. Only the steps themselves are timed, not rendering.
	//
	// Each scene first settles: it runs for a while without being measured, so scenes that spawn their bodies over time
	// are full, and the first impacts have calmed down, before measuring starts. Sleeping is off for the whole run.
	class BenchmarkRunner
	{
	public:
		static constexpr float kSettleSeconds = 10.0f;      // Simulated, per scene: run but not measured
		static constexpr float kSimulatedSeconds = 15.0f;   // Simulated, per scene: measured

		// Starts a run. 'label' goes into the file name and every row, e.g. "before refactor".
		void Start(const std::string& label, int demoToRestore, float fixedDt);

		void Cancel();

		bool IsRunning() const { return state != State::Idle; }

		// The demo the application must load now, or -1. Call once per frame, before stepping.
		int TakeDemoToLoad();

		// Call right after loading the demo returned by TakeDemoToLoad.
		void OnDemoLoaded(Demos::Demo& demo, Quanta::PhysicsWorld* world);

		// Runs and times this frame's step. Call once per frame instead of the usual fixed-step loop.
		void Step(Demos::Demo& demo, Quanta::PhysicsWorld* world);

		// Once the run ends: the demo that was open before it, to load again; -1 otherwise. Reading it clears it.
		int TakeDemoToRestore();

		// A short status for the menu bar, e.g. "Benchmark 2/3: Rigidbody Pile 41%".
		std::string GetStatus() const;

		// Where the last run was written, empty if none, or the error that stopped it.
		const std::string& GetLastResult() const { return lastResult; }

	private:
		enum class State { Idle, Load, Run };

		// The statistics of one scene.
		struct SceneResult
		{
			std::string name;
			int substeps = 0;
			int workers = 0;
			double averageMs = 0.0, minMs = 0.0, maxMs = 0.0, medianMs = 0.0, p95Ms = 0.0, p99Ms = 0.0, stdDevMs = 0.0, totalMs = 0.0;
			double averageContacts = 0.0;
			int maxContacts = 0;

			// The scene at its last step.
			int rigidbodies = 0, softbodies = 0, particles = 0, joints = 0;

			// The constraint colouring, averaged over the counted steps.
			double averageColours = 0.0, averageColouredItems = 0.0, averageSerialItems = 0.0, averageLargestColour = 0.0;
			int maxColours = 0;

			// Profile builds only: the average time per step of every timer inside the step.
			std::vector<std::pair<std::string, double>> stages;
		};

		State state = State::Idle;
		std::string label;
		float fixedDt = 0.02f;
		int settleSteps = 0;        // Per scene, not measured
		int stepsPerScene = 0;      // Per scene, measured

		std::vector<int> scenes;    // Registry indices of the benchmark demos
		int sceneCursor = 0;
		int restoreIndex = -1;
		int pendingRestore = -1;

		// The scene being run.
		int stepsDone = 0;
		std::vector<double> stepTimes;      // ms, counted steps only
		double contactSum = 0.0;
		int maxContacts = 0;
		double colourSum = 0.0, colouredItemSum = 0.0, serialItemSum = 0.0, largestColourSum = 0.0;
		int maxColours = 0;
		int rigidbodyCount = 0, softbodyCount = 0, particleCount = 0, jointCount = 0;
		int substeps = 0;
		int workers = 0;
		std::vector<std::pair<std::string, double>> stageSums;   // Profile builds: name, total ms over the counted steps

		std::vector<SceneResult> results;
		std::string lastResult;

		void FinishScene();
		void FinishRun();
		bool WriteCsv(std::string& path) const;
	};
}
