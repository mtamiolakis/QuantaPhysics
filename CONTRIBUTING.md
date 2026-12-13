# Contributing to Quanta

Thank you for your interest in Quanta! This is an open-source project under the [MIT License](LICENSE).
Bug reports, fixes and improvements are all welcome.

Please read this page before opening a PR. PRs that skip the steps described below will be closed.

## Reporting a bug

Open an issue and describe:

- What you expected to happen and what happened instead.
- The smallest code or scene that shows the problem. A sample demo or a unit test is ideal.
- The Quanta version (`Quanta::GetVersionString()`), your compiler, the `QUANTA_SIMD` setting, and whether it's in a Debug or a Release build.

Before reporting an issue, try running your simulation in a Debug build. In debug, asserts and log warnings often point straight at the problem.

## Before you start a change

- **Small bug fixes**, typos and documentation fixes: open a pull request directly.
- **New features, API changes and larger changes**: open an issue first to discuss them.
  Please, don't create a PR for a feature that is not discussed, otherwise your PR will be closed.

## Contributor License Agreement

Contributions need a signed [Contributor License Agreement](CLA.md).
On your first PR, a bot asks you to sign it. This one signature covers all your future contributions.

**What this means**
You keep the copyright to your work. The agreement gives the project permission to use and relicense it,
so Quanta can adapt its licensing in the future without tracking down every contributor.
If your employer owns the rights to your work, they need to approve your contribution first.

## Building and testing

You need a C++17 compiler and CMake 3.25 or newer. These commands build the engine and the unit tests without the samples, and run the tests:

```
cmake -B build -DQUANTA_BUILD_SAMPLES=OFF
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

Repeat the last two with `Release`. CI runs the same steps on every pull request, and both configurations must pass.

On Windows, `generate_vs_projects.bat` generates a Visual Studio solution with the samples in the `build` folder, and `build.bat` builds everything.

- Add or update tests in `Tests/` for any change in behavior. The tests use [doctest](https://github.com/doctest/doctest).
- For changes that affect the simulation, also run the samples and check the demos that use the feature.
- For changes that affect performance, compare the Benchmarks demos in a Release build before and after.
  See the [performance page](https://mtamiolakis.github.io/QuantaPhysics/performance.html) for how to measure.

## Code style

Match the code around your change. In short:

- Braces on their own lines.
- `PascalCase` for types and functions, `camelCase` for variables and members.
- Public API is documented with `/** @brief ... */` comments, which become the [API reference](https://mtamiolakis.github.io/QuantaPhysics/).
  Internal code uses brief `//` comments to explain certain code decisions.

In general look at the rest of the code and try to mimick its coding style, so that the source code keeps its uniformity.

## Pull requests

- One focused change per pull request, branched from `main`.
- Describe what the change does and why, and link the issue it fixes, for example `Fixes #123`.
- Pull requests are squashed when merged, so don't worry about the commit history.

## Questions

For questions about using Quanta, open a discussion or an issue.
